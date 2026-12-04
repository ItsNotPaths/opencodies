// A DR1 car's constants (the game-neutral Car, ../car.zig) into car.State and back. init copies them in, as
// Car::processCarType (0xf57b00) copies CarType into the Car; specOf reads them back. Car wheel order RL RR FL FR:
// a per-axle value comes from wheel 2 (front) or wheel 0 (rear). Also the step's ground.Material from the neutral
// Material (../material.zig) and back, and the car and material files (ZON).
const std = @import("std");
const spec = @import("../car.zig");
const material_model = @import("../material.zig");
const mesh = @import("../shared/mesh.zig");
const car_model = @import("car.zig");
const drivetrain_model = @import("drivetrain.zig");
const ground_model = @import("ground.zig");
const suspension = @import("suspension.zig");
const wheel_model = @import("wheel.zig");

const Car = spec.Car;
const Material = material_model.Material;
const State = car_model.State;

const drivetrain_wheel = [4]usize{ 2, 3, 0, 1 }; // the drivetrain's FL FR RL RR

// the damage state: not car data, so init takes it from outside (undamaged for a new car)
pub const Damage = struct {
    car: car_model.Damage, // its wear template is the Car's
    springs: [4]suspension.Damage,
    wing_effect: [2]f32,
    rotational_resistance: [4]f32,
    clutch_effect: f32,
    cutout_frequency: f32,
    exhaust: f32,
    turbo: f32,
    visual_angle: [4]f32, // W+0x1bc
    render_offsets: [4][4]f32, // car+0x60, Car::updateDamagedWheelRenderOffsets 0xf0cfe0 sets it from the damaged model
};

// a new car: every scale 1, nothing broken (gearbox_state 8: working)
pub const undamaged: Damage = .{
    .car = .{
        .steer_wobble = 0,
        .gearbox = 0,
        .gear_drop = 0,
        .gearbox_state = 8,
        .misalign = @splat(0),
        .disconnect_steering = @splat(false),
        .brake_scale = @splat(1),
        .detached = @splat(false),
        .burst = @splat(false),
        .wear = std.mem.zeroes(wheel_model.Wear),
    },
    .springs = @splat(.{ .spring = 1, .anti_roll = 1, .damper = 1 }),
    .wing_effect = @splat(1),
    .rotational_resistance = @splat(0),
    .clutch_effect = 1,
    .cutout_frequency = 0,
    .exhaust = 0,
    .turbo = 0,
    .visual_angle = @splat(0),
    .render_offsets = std.mem.zeroes([4][4]f32),
};

// Engine::s_seaLevel of a sea level in m: whole mm, obfuscated as aero.airDensity reads it
pub fn seaLevelRaw(metres: f64) u64 {
    const millimetres: i64 = @intFromFloat(@round(metres * 1000));
    return @as(u64, @bitCast(millimetres)) *% 0x7c2a7a0ba017ee15; // the inverse of airDensity's factor
}

pub fn damageOf(state: State) Damage {
    var angle: [4]f32 = undefined;
    for (&angle, state.wheels) |*target, wheel| target.* = wheel.visual_damage_angle;
    return .{
        .car = state.damage,
        .springs = state.springs.damage,
        .wing_effect = state.aerodynamics.wing_effect,
        .rotational_resistance = state.side.rotational_resistance,
        .clutch_effect = state.side.clutch_effect,
        .cutout_frequency = state.engine.cutout_frequency,
        .exhaust = state.engine.exhaust_damage,
        .turbo = state.engine.turbo.damage_scale,
        .visual_angle = angle,
        .render_offsets = state.render_offsets,
    };
}

// the car at rest at pose (body rows: left, back, up, position); sea_level_raw: the stage's Engine::s_seaLevel
pub fn init(car: Car, pose: [4][4]f32, sea_level_raw: u64, damage: Damage) State {
    var state = std.mem.zeroes(State);
    setDamage(&state, damage);
    apply(car, &state);
    rest(&state, car, pose, sea_level_raw);
    car_model.syncSide(&state);
    return state;
}

fn setDamage(state: *State, damage: Damage) void {
    state.damage = damage.car;
    state.springs.damage = damage.springs;
    state.aerodynamics.wing_effect = damage.wing_effect;
    state.side.rotational_resistance = damage.rotational_resistance;
    state.side.clutch_effect = damage.clutch_effect;
    state.engine.cutout_frequency = damage.cutout_frequency;
    state.engine.exhaust_damage = damage.exhaust;
    state.engine.turbo.damage_scale = damage.turbo;
    for (&state.wheels, damage.visual_angle) |*wheel, angle| wheel.visual_damage_angle = angle;
    state.render_offsets = damage.render_offsets;
}

// every field the step only reads, from constants; the state is left alone. The step has no nulls: an absent part becomes
// 0 or false, unless noted
pub fn apply(car: Car, state: *State) void {
    state.body.mass = car.mass;
    state.body.inverse_mass = 1 / car.mass;
    state.body.inertia = car.inertia;
    state.wheel_count = 4;
    state.system.wheel_count = 4;
    state.system.computer_driver_centre_of_mass_offset = 0;
    state.system.minimum_speed_for_normal_model = 0;
    state.system.ground_geometries = 0;
    state.system.anti_lock_period = car.anti_lock_period orelse 0;
    state.wheel_geometry = .{ true, true, true, true };
    for (car.wheels, &state.wheels, &state.data, 0..) |fitted, *wheel, *data, index| {
        applyWheel(fitted, wheel, data);
        state.side.radius[index] = fitted.radius;
        state.side.maximum_brake_torque[index] = fitted.maximum_brake_torque;
    }
    for (&state.drivetrain.wheels, drivetrain_wheel) |*wheel, index| wheel.state.inertia = car.wheels[index].inertia;
    applySetup(car, state);
    applyEngine(car, state);
    applyDrivetrain(car, state);
    applyAero(car, state);

    state.steering_lock = car.steer_lock orelse 0;
    state.pad_minimum_lock = car.pad_minimum_lock orelse 0;
    state.lowest_speed_maximum_lock = car.full_lock_speed orelse 0;
    state.steering_sensitivity = car.steer_sensitivity orelse 0;
    state.steering_linearity = car.pad_linearity.?;
    state.pad_assists = car.pad_assists orelse false;
    state.visual_turn_rate = car.visual_turn_rate orelse 0;
    state.ackerman = .{ .wheels = car.steered_wheels orelse [2]u32{ 3, 2 }, .track = car.track, .wheelbase = car.wheelbase }; // the front wheels
    state.aids = car.aids orelse std.mem.zeroes(car_model.Aids);
    state.stability = car.stability orelse 0;
    const launch = car.launch orelse std.mem.zeroes(spec.Launch);
    state.launch.enabled = launch.enabled;
    state.optimum_launch_revolutions = launch.optimum_revolutions;
    state.automatic_handbrake_enabled = car.automatic_handbrake orelse false;
    state.springs.axles = .{ car.wheels[2].spring.two_segment.axle, car.wheels[0].spring.two_segment.axle };
    state.springs.load_scale = car.spring_load_scale orelse 1;
    state.damage.wear = car.tyre_wear orelse std.mem.zeroes(wheel_model.Wear);
    state.tyre_wear_rate = car.tyre_wear_rate orelse 0;
    state.settings = car.tyre_effects orelse 0;
    state.locked_axles = car.rigid_axles orelse 0;
    const wiper = car.wiper orelse std.mem.zeroes(spec.Wiper);
    state.wiper.visual_offset = wiper.visual_offset;
    state.wiper.hold_time = wiper.hold_time;
    state.wiper.sweep_time = wiper.sweep_time;
    state.wiper.only_when_moving = wiper.only_when_moving;
    state.automatic_recover = car.automatic_recover orelse false;
}

fn applyWheel(fitted: spec.Wheel, wheel: *suspension.Wheel, data: *suspension.WheelData) void {
    const graphs = fitted.tyre.graphs;
    wheel.rest_position = .{ fitted.rest_position[0], fitted.rest_position[1], fitted.rest_position[2], 1 };
    data.spring_axis = .{ fitted.spring_axis[0], fitted.spring_axis[1], fitted.spring_axis[2], 0 };
    wheel.radius = fitted.radius;
    wheel.tyre_radius = fitted.radius;
    wheel.radius_modifier = 0;
    wheel.inertia = fitted.inertia;
    wheel.minimum_height = fitted.minimum_height;
    wheel.maximum_height = fitted.maximum_height;
    wheel.bump_stop_height = fitted.bump_stop_height;
    wheel.spring_top_height = fitted.spring.two_segment.top_height;
    wheel.slow_bump = fitted.slow_bump;
    wheel.fast_bump = fitted.fast_bump.?;
    wheel.slow_rebound = fitted.slow_rebound;
    wheel.fast_rebound = fitted.fast_rebound.?;
    wheel.bump_zone = fitted.bump_zone.?;
    wheel.rebound_zone = fitted.rebound_zone.?;
    wheel.anti_roll = fitted.anti_roll;
    data.base_tyre_spring = fitted.tyre_spring.?;
    data.base_tyre_damping = fitted.tyre_damping.?;
    data.maximum_depth = fitted.tyre_depth.?;
    data.tangent_peak_slip = fitted.tangent_peak_slip.?;
    data.peak_slip_ratio = fitted.peak_slip_ratio.?;
    wheel.grip_coefficient = fitted.grip.?;
    wheel.tyre.legacy = graphs.legacy;
    wheel.camber = graphs.camber;
    wheel.burst_grip = graphs.burst_grip;
    wheel.maximum_brake_torque = fitted.maximum_brake_torque;
    wheel.handbrake = fitted.handbrake;
    wheel.drive_proportion = fitted.drive_proportion;
    wheel.width = fitted.width orelse 0;
    wheel.maximum_radius = fitted.maximum_radius orelse fitted.radius;
    wheel.critical_cosine = fitted.side_cosine orelse 0;
    wheel.toe_in = fitted.toe_in orelse 0;
}

fn applySetup(car: Car, state: *State) void {
    const torque = car.engine.curve.torque;
    const gearbox = car.gearbox;
    const front, const rear = .{ car.wheels[2], car.wheels[0] };
    const no_toe = std.mem.zeroes(suspension.DynamicCamber);
    const no_roll = [3]f32{ 0, 0, 0 };
    const return_rates = car.steer_return_rates orelse [2]f32{ 0, 0 };
    state.setup = .{
        .jump = .{ car.jump_rates.?[1], car.jump_cap.?, car.jump_rates.?[0] },
        .drift_friction_control = car.drift_friction_control orelse false,
        .donut_damping = car.donut_damping orelse false,
        .momentum_boost = torque.momentum_boost,
        .engine_layout = torque.layout,
        .clutch = gearbox.clutch_rates orelse std.mem.zeroes([2]car_model.ClutchRates),
        .clutch_points = gearbox.clutch_points orelse std.mem.zeroes([4]f32),
        .steering = .{
            .low_rate = car.steer_rate.?[0],
            .low_speed = car.steer_rate_speeds.?[0],
            .high_rate = car.steer_rate.?[1],
            .high_speed = car.steer_rate_speeds.?[1],
            .return_centre = return_rates[0],
            .return_desired = return_rates[1],
        },
        .lock_by_graph = car.lock_by_graph orelse false,
        .pad_lock = car.pad_lock.?,
        .pad_lock_scale = car.pad_lock_step.?,
        .counter_steer = car.counter_steer orelse false,
        .toe = .{ front.toe_change orelse no_toe, rear.toe_change orelse no_toe },
        .camber = .{ front.tyre.graphs.dynamic_camber, rear.tyre.graphs.dynamic_camber },
        .roll_centre = .{ front.roll_centre orelse no_roll, rear.roll_centre orelse no_roll },
        .heat = car.tyre_heat orelse std.mem.zeroes(wheel_model.Heat),
        .reverse = gearbox.reverse orelse std.mem.zeroes(car_model.Reverse),
        .handbrake_strength = car.handbrake_strength,
    };
}

const no_fuel = std.mem.zeroes(spec.Fuel);

fn applyEngine(car: Car, state: *State) void {
    const torque = car.engine.curve.torque;
    const starter = car.engine.starter orelse std.mem.zeroes(spec.Starter);
    const fuel = car.fuel orelse no_fuel;
    const engine = &state.engine;
    engine.inertia = car.engine.inertia;
    engine.idle = car.engine.idle;
    engine.revolution_limit = car.engine.revolution_limit;
    engine.starter_strength = starter.strength;
    engine.starter.time_scale = starter.time_scale;
    engine.friction = torque.friction;
    engine.friction_drive = torque.friction_drive;
    engine.torque = torque.table;
    engine.restrictor = torque.restrictor;
    engine.revolution_step = torque.step;
    engine.maximum_power = torque.maximum_power;
    engine.maximum_torque = torque.maximum_torque;
    engine.power_scale = torque.power_scale;
    engine.difficulty = torque.difficulty;
    engine.drivetrain_friction_scale = torque.drivetrain_friction_scale;
    engine.fuel.tank = fuel.burned;
    engine.fuel.capacity = if (fuel.burned) fuel.capacity else 0;
    engine.fuel.full_tank_weight = if (fuel.burned) fuel.full_tank_weight else 0;

    const turbo = &engine.turbo;
    turbo.capacity = torque.capacity;
    turbo.enabled = car.engine.turbo != null;
    const turbo_constants = car.engine.turbo orelse std.mem.zeroes(spec.Turbo);
    turbo.inlet_volume = turbo_constants.inlet_volume;
    turbo.inlet_torque = turbo_constants.inlet_torque;
    turbo.inlet_pressure_cap = turbo_constants.inlet_pressure_cap;
    turbo.outlet_volume = turbo_constants.outlet_volume;
    turbo.outlet_torque = turbo_constants.outlet_torque;
    turbo.outlet_pressure_cap = turbo_constants.outlet_pressure_cap;
    turbo.inertia = turbo_constants.inertia;
    turbo.inlet_rate = turbo_constants.inlet_rate;
    turbo.square_factor = turbo_constants.square_factor;
    turbo.outlet_input_rate = turbo_constants.outlet_input_rate;
    turbo.revolutions_for_boost = turbo_constants.revolutions_for_boost;
    turbo.spool_revolutions_for_boost = turbo_constants.spool_revolutions_for_boost;
    turbo.spool_revolutions_maximum = turbo_constants.spool_revolutions_maximum;
    turbo.maximum_boost = turbo_constants.maximum_boost;
    turbo.peak = car.engine.revolution_limit;
}

fn applyDrivetrain(car: Car, state: *State) void {
    const tree = car.differentials.tree;
    const drivetrain = &state.drivetrain;
    drivetrain.engine_inertia = car.engine.inertia;
    drivetrain.revolution_limit = car.engine.revolution_limit;
    drivetrain.clutch.friction = car.gearbox.clutch_torque;
    applyDiff(&drivetrain.centre, tree.centre);
    applyDiff(&drivetrain.front, tree.front);
    applyDiff(&drivetrain.rear, tree.rear);
    state.side.centre_index = @backingInt(tree.centre.kind);
    state.side.clutch_on_handbrake = tree.clutch_on_handbrake;
    state.side.handbrake_uses_rear_clutch = tree.handbrake_uses_rear_clutch;

    const gearbox = car.gearbox;
    const transmission = &state.transmission;
    transmission.ratios = gearbox.ratios;
    transmission.top_gear = gearbox.top_gear;
    transmission.crossover = gearbox.crossover orelse std.mem.zeroes([11]f32);
    transmission.shift_time = gearbox.shift_time orelse [2]f32{ 0, 0 };
    transmission.automatic_gearbox = gearbox.automatic_gearbox orelse false;
    transmission.automatic_clutch = gearbox.automatic_clutch orelse false;
    transmission.automatic_reverse = gearbox.automatic_reverse orelse false;
    transmission.manual_override = gearbox.manual_override orelse false;
    transmission.manual_upshift = gearbox.manual_upshift orelse false;
    transmission.dual_clutch = gearbox.dual_clutch orelse false;
}

fn applyDiff(target: *drivetrain_model.Diff, source: spec.TreeDiff) void {
    target.kind = source.kind;
    target.bias = source.bias;
    target.driving_bias = source.driving_bias;
    target.braking_bias = source.braking_bias;
    target.preload = source.preload;
    target.viscosity = source.viscosity;
    target.clutch_torque = source.clutch_torque;
    target.clutch_bias = source.clutch_bias;
}

fn applyAero(car: Car, state: *State) void {
    const directional = car.aerodynamics.directional;
    const aero = &state.aerodynamics;
    aero.side_drag, aero.vertical_drag, aero.forward_drag = @as([3]f32, car.drag.?);
    aero.reverse_drag = directional.reverse_drag;
    aero.centre_x = directional.centre_x;
    aero.centre_y = directional.centre_y;
    aero.downforce_central = directional.downforce_central;
    aero.downforce = directional.downforce;
    aero.wing_drag = directional.wing_drag;
    aero.pressure_centre = directional.pressure_centre;
    aero.pressure_centre_air = directional.pressure_centre_air;
    aero.legacy_rolling = directional.legacy_rolling;
    aero.legacy_downforce = directional.legacy_downforce;
    aero.pikes_peak = directional.pikes_peak;
    aero.drag_scale = directional.drag_scale;
    aero.legacy_downforce_central = directional.downforce_central[0];
    aero.legacy_centre = .{ directional.pressure_centre, directional.pressure_centre_air };
    aero.axle_forward = .{ -car.wheels[2].rest_position[1], -car.wheels[0].rest_position[1] };
}

// the state at rest, as the resets leave it (Engine::reset 0xf1a1d0, SuspensionSystem::reset 0xf32da0, the Car
// constructor's first gear); the per-frame copies of the constants too
fn rest(state: *State, car: Car, pose: [4][4]f32, sea_level_raw: u64) void {
    const frame: suspension.Frame = .{ .rows = pose, .velocity = .{ 0, 0, 0, 0 }, .angular_velocity = .{ 0, 0, 0, 0 } };
    state.body.rows = pose;
    state.start = frame;
    state.end = frame;
    state.world_body.centre_of_mass = pose[3];
    state.altitude = pose[3][2];
    state.aerodynamics.altitude = pose[3][2];
    state.sea_level_raw = sea_level_raw;
    state.aerodynamics.sea_level_raw = sea_level_raw;
    state.normal_inertia = state.body.inertia;

    for (&state.wheels, &state.data) |*wheel, *data| {
        data.external_grip = 1;
        data.height_if_on_ground = -1000;
        data.height_if_on_ground_next = -1000;
        data.perceived_inertia = wheel.inertia;
        data.tyre_spring = data.base_tyre_spring;
        data.tyre_damping = data.base_tyre_damping;
        data.active_maximum_depth = data.maximum_depth;
        data.rebound_rate = (0 * wheel.slow_rebound + wheel.fast_rebound) / wheel.slow_rebound;
        data.bump_rate = wheel.fast_bump / wheel.slow_bump;
        wheel.direction = .{ 1, 0 };
        wheel.render_direction = .{ 1, 0 };
        wheel.previous_render_direction = .{ 1, 0 };
        wheel.grip_for_computer_driver = .{ 1, 1 };
        wheel.contact_surface = ground_model.none;
        wheel.contacted = .{ ground_model.none, ground_model.none, ground_model.none };
        wheel.temperature = @splat(state.setup.heat.ambient);
        wheel.brake_temperature = 293.15;
        wheel.cosine_up = 1;
        wheel.damper_bump_multiple = 1;
        wheel.tyre.slip_window = 1;
        wheel.tyre.forces = .{};
    }
    wheel_model.precalculate(&state.solver, &state.wheels, pose); // the patch points under the hubs
    for (&state.wheels, state.solver.relative_position) |*wheel, offset| wheel.patch_point = @as(@Vector(4, f32), offset) + @as(@Vector(4, f32), pose[3]);

    const engine = &state.engine;
    state.side.engine_rate = engine.idle;
    engine.rate = engine.idle;
    engine.previous_rate = engine.idle;
    engine.delayed_rate = engine.idle;
    engine.since_revolution_cut = 9999;
    engine.drift_friction = .{ 1, 1 };
    engine.starter.strength = 1;
    engine.turbo.rotation_rate = @as(f32, std.math.pi) * engine.turbo.spool_revolutions_for_boost / 30;
    const fuel = car.fuel orelse no_fuel;
    state.fuel_level = fuel.capacity;
    if (fuel.burned) engine.fuel.current = fuel.capacity;

    const transmission = &state.transmission;
    transmission.gear = 1;
    transmission.previous = 1;
    state.system.gear_ratio = transmission.ratios[1];
    state.gear_request = 11;
    state.best_gear = 1;
    state.since_gear_up = std.math.floatMax(f32);
    state.since_gear_down = std.math.floatMax(f32);
    state.permit_reverse = true;
    state.lock = .{ -state.steering_lock, state.steering_lock };
    state.jump_inertia = 1;
    state.wall_material = ground_model.none;
    state.wiper.forward = true;

    const drivetrain = &state.drivetrain;
    drivetrain.engine = .{ .inertia = drivetrain.engine_inertia }; // drivetrain::Engine::reset 0xedbef0; integrate keeps it
    drivetrain.random.index = 625; // seeds itself on the first draw
    drivetrain.clutch.load = 1;
    drivetrain.clutch.damage_scale = 1;
    drivetrain.rear_clutch.ratio = 1;
    for ([_]*drivetrain_model.Diff{ &drivetrain.centre, &drivetrain.front, &drivetrain.rear }) |diff| diff.override = 1;
}

// the Car of a state; ground: its tyre compounds and the car fields the ground query reads
pub fn specOf(state: State, ground: ground_model.Ground) Car {
    const engine = state.engine;
    const transmission = state.transmission;
    const setup = state.setup;
    const aero = state.aerodynamics;
    const turbo = engine.turbo;
    var wheels: [4]spec.Wheel = undefined;
    for (&wheels, 0..) |*wheel, index| wheel.* = wheelOf(state, ground, index);
    return .{
        .mass = state.body.mass,
        .inertia = state.body.inertia,
        .wheels = wheels,
        .drag = .{ aero.side_drag, aero.vertical_drag, aero.forward_drag },
        .aerodynamics = .{ .directional = .{
            .reverse_drag = aero.reverse_drag,
            .centre_x = aero.centre_x,
            .centre_y = aero.centre_y,
            .downforce_central = aero.downforce_central,
            .downforce = aero.downforce,
            .wing_drag = aero.wing_drag,
            .pressure_centre = aero.pressure_centre,
            .pressure_centre_air = aero.pressure_centre_air,
            .legacy_rolling = aero.legacy_rolling,
            .legacy_downforce = aero.legacy_downforce,
            .pikes_peak = aero.pikes_peak,
            .drag_scale = aero.drag_scale,
        } },
        .engine = .{ .inertia = engine.inertia, .idle = engine.idle, .revolution_limit = engine.revolution_limit, .curve = .{ .torque = .{
            .step = engine.revolution_step,
            .table = engine.torque,
            .friction = engine.friction,
            .friction_drive = engine.friction_drive,
            .restrictor = engine.restrictor,
            .capacity = engine.turbo.capacity,
            .maximum_power = engine.maximum_power,
            .maximum_torque = engine.maximum_torque,
            .power_scale = engine.power_scale,
            .difficulty = engine.difficulty,
            .drivetrain_friction_scale = engine.drivetrain_friction_scale,
            .layout = setup.engine_layout,
            .momentum_boost = setup.momentum_boost,
        } }, .starter = .{ .strength = engine.starter_strength, .time_scale = engine.starter.time_scale }, .turbo = if (!turbo.enabled) null else .{
            .inlet_volume = turbo.inlet_volume,
            .inlet_torque = turbo.inlet_torque,
            .inlet_pressure_cap = turbo.inlet_pressure_cap,
            .outlet_volume = turbo.outlet_volume,
            .outlet_torque = turbo.outlet_torque,
            .outlet_pressure_cap = turbo.outlet_pressure_cap,
            .inertia = turbo.inertia,
            .inlet_rate = turbo.inlet_rate,
            .square_factor = turbo.square_factor,
            .outlet_input_rate = turbo.outlet_input_rate,
            .revolutions_for_boost = turbo.revolutions_for_boost,
            .spool_revolutions_for_boost = turbo.spool_revolutions_for_boost,
            .spool_revolutions_maximum = turbo.spool_revolutions_maximum,
            .maximum_boost = turbo.maximum_boost,
        } },
        // without the engine's tank nothing burns the fuel, so it is still full; its weight is then not in State
        .fuel = if (engine.fuel.tank)
            .{ .capacity = engine.fuel.capacity, .full_tank_weight = engine.fuel.full_tank_weight, .burned = true }
        else
            .{ .capacity = state.fuel_level, .full_tank_weight = 0, .burned = false },
        .gearbox = .{
            .ratios = transmission.ratios,
            .top_gear = transmission.top_gear,
            .clutch_torque = state.drivetrain.clutch.friction,
            .shift_time = transmission.shift_time,
            .crossover = transmission.crossover,
            .clutch_rates = setup.clutch,
            .clutch_points = setup.clutch_points,
            .reverse = setup.reverse,
            .automatic_gearbox = transmission.automatic_gearbox,
            .automatic_clutch = transmission.automatic_clutch,
            .automatic_reverse = transmission.automatic_reverse,
            .manual_override = transmission.manual_override,
            .manual_upshift = transmission.manual_upshift,
            .dual_clutch = transmission.dual_clutch,
        },
        .differentials = .{ .tree = .{
            .centre = treeDiffOf(state.drivetrain.centre),
            .front = treeDiffOf(state.drivetrain.front),
            .rear = treeDiffOf(state.drivetrain.rear),
            .handbrake_uses_rear_clutch = state.side.handbrake_uses_rear_clutch,
            .clutch_on_handbrake = state.side.clutch_on_handbrake,
        } },
        .launch = .{ .enabled = state.launch.enabled, .optimum_revolutions = state.optimum_launch_revolutions },
        .handbrake_strength = setup.handbrake_strength,
        .automatic_handbrake = state.automatic_handbrake_enabled,
        .anti_lock_period = state.system.anti_lock_period,
        .aids = state.aids,
        .stability = state.stability,
        .drift_friction_control = setup.drift_friction_control,
        .donut_damping = setup.donut_damping,
        .automatic_recover = state.automatic_recover,
        .bumps = .{ .surface_factor = 0, .amplification = ground.car.bump_scale }, // DR1 does not read the factor (setup+0x2e8)
        .spring_load_scale = state.springs.load_scale,
        .rigid_axles = state.locked_axles,
        .tyre_heat = setup.heat,
        .tyre_wear = state.damage.wear,
        .tyre_wear_rate = state.tyre_wear_rate,
        .tyre_effects = state.settings,
        .contact_mode = ground.car.simulation_type,
        .pad_lock = setup.pad_lock,
        .pad_lock_step = setup.pad_lock_scale,
        .pad_linearity = state.steering_linearity,
        .steer_rate = .{ setup.steering.low_rate, setup.steering.high_rate },
        .steer_rate_speeds = .{ setup.steering.low_speed, setup.steering.high_speed },
        .track = state.ackerman.track,
        .wheelbase = state.ackerman.wheelbase,
        .steer_lock = state.steering_lock,
        .pad_minimum_lock = state.pad_minimum_lock,
        .full_lock_speed = state.lowest_speed_maximum_lock,
        .lock_by_graph = setup.lock_by_graph,
        .counter_steer = setup.counter_steer,
        .steer_sensitivity = state.steering_sensitivity,
        .pad_assists = state.pad_assists,
        .steer_return_rates = .{ setup.steering.return_centre, setup.steering.return_desired },
        .steered_wheels = state.ackerman.wheels,
        .visual_turn_rate = state.visual_turn_rate,
        .jump_rates = .{ setup.jump[2], setup.jump[0] },
        .jump_cap = setup.jump[1],
        .wiper = .{
            .visual_offset = state.wiper.visual_offset,
            .hold_time = state.wiper.hold_time,
            .sweep_time = state.wiper.sweep_time,
            .only_when_moving = state.wiper.only_when_moving,
        },
    };
}

fn wheelOf(state: State, ground: ground_model.Ground, index: usize) spec.Wheel {
    const wheel = state.wheels[index];
    const data = state.data[index];
    const axle: usize = if (index < 2) 1 else 0; // the axle: 0 front, 1 rear
    return .{
        .rest_position = wheel.rest_position[0..3].*,
        .spring_axis = data.spring_axis[0..3].*,
        .radius = wheel.radius,
        .maximum_radius = wheel.maximum_radius,
        .width = wheel.width,
        .side_cosine = wheel.critical_cosine,
        .inertia = wheel.inertia,
        .minimum_height = wheel.minimum_height,
        .maximum_height = wheel.maximum_height,
        .bump_stop_height = wheel.bump_stop_height,
        .spring = .{ .two_segment = .{ .axle = state.springs.axles[axle], .top_height = wheel.spring_top_height } },
        .slow_bump = wheel.slow_bump,
        .fast_bump = wheel.fast_bump,
        .slow_rebound = wheel.slow_rebound,
        .fast_rebound = wheel.fast_rebound,
        .bump_zone = wheel.bump_zone,
        .rebound_zone = wheel.rebound_zone,
        .anti_roll = wheel.anti_roll,
        .roll_centre = state.setup.roll_centre[axle],
        .toe_in = wheel.toe_in,
        .toe_change = state.setup.toe[axle],
        .tyre_spring = data.base_tyre_spring,
        .tyre_damping = data.base_tyre_damping,
        .tyre_depth = data.maximum_depth,
        .tangent_peak_slip = data.tangent_peak_slip,
        .peak_slip_ratio = data.peak_slip_ratio,
        .grip = wheel.grip_coefficient,
        .tyre = .{ .graphs = .{
            .compound = ground.compounds[index][0..ground.compound_lens[index]],
            .legacy = wheel.tyre.legacy,
            .camber = wheel.camber,
            .dynamic_camber = state.setup.camber[axle],
            .burst_grip = wheel.burst_grip,
        } },
        .maximum_brake_torque = wheel.maximum_brake_torque,
        .handbrake = wheel.handbrake,
        .drive_proportion = wheel.drive_proportion,
    };
}

fn treeDiffOf(diff: drivetrain_model.Diff) spec.TreeDiff {
    return .{
        .kind = diff.kind,
        .bias = diff.bias,
        .driving_bias = diff.driving_bias,
        .braking_bias = diff.braking_bias,
        .preload = diff.preload,
        .viscosity = diff.viscosity,
        .clutch_torque = diff.clutch_torque,
        .clutch_bias = diff.clutch_bias,
    };
}

// the ground updateAll takes for constants in state on track; materials: by the track's material index
pub fn groundOf(car: Car, state: State, track: *const mesh.Mesh, materials: [*]const ground_model.Material) ground_model.Ground {
    var ground: ground_model.Ground = .{
        .track = track,
        .materials = materials,
        .compounds = undefined,
        .compound_lens = undefined,
        .car = .{
            .render_offsets = state.render_offsets,
            .detached = state.damage.detached,
            .speed = state.speed,
            .bump_scale = car.bumps.?.amplification,
            .simulation_type = car.contact_mode orelse 0,
        },
    };
    for (car.wheels, &ground.compounds, &ground.compound_lens) |fitted, *compound, *length| {
        compound.* = fitted.tyre.graphs.compound.ptr;
        length.* = @intCast(fitted.tyre.graphs.compound.len);
    }
    return ground;
}

// all materials, picked by the track's material codes; a code not in the list gets zeroes
pub fn trackMaterials(allocator: std.mem.Allocator, track: *const mesh.Mesh, all: []const Material) ![]ground_model.Material {
    const result = try allocator.alloc(ground_model.Material, track.materials.len);
    for (result, track.materials) |*entry, track_material| {
        entry.* = std.mem.zeroes(ground_model.Material);
        for (all) |source| {
            if (std.mem.eql(u8, &source.code(), &track_material.code())) entry.* = groundMaterial(source);
        }
    }
    return result;
}

// the step's material: the name's code, the bumps by distance, the loose ground and tyre class as one Surface.
// The step has no nulls: an absent effect becomes the value without it
pub fn groundMaterial(material: Material) ground_model.Material {
    var simulation: suspension.Surface = undefined;
    const loose = material.loose orelse std.mem.zeroes(material_model.Loose); // firm ground
    inline for (@typeInfo(material_model.Loose).@"struct".field_names) |name| @field(simulation, name) = @field(loose, name);
    simulation.tyre_code = material.tyre_class orelse 0; // the tyre's graphs off the ground
    const none: material_model.Slowdown = .{ .full_speed = 1 }; // 0, without a 0/0
    return .{
        .code = material.code(),
        .ellipsoid = material.ellipsoid orelse false,
        .bumps_wavelength = material.bumps.by_distance.wavelength,
        .bumps_magnitude = material.bumps.by_distance.magnitude,
        .depth = material.depth,
        .simulation = simulation,
        .slowdown = .{ slowdownTo(material.slowdown), slowdownTo(material.wall_slowdown orelse none), slowdownTo(material.edge_slowdown orelse none) },
        .wear_multiple = material.wear orelse 1,
        .dirt_buildup = material.dirt_buildup orelse false,
        .roughness = material.roughness orelse 0,
    };
}

// back: groundMaterial(materialOf(ground_material)) has its bits; grip, hardness and side drag stay null
pub fn materialOf(ground_material: ground_model.Material) Material {
    var loose: material_model.Loose = undefined;
    inline for (@typeInfo(material_model.Loose).@"struct".field_names) |name| @field(loose, name) = @field(ground_material.simulation, name);
    return .{
        .name = material_model.named("dr1", ground_material.code),
        .depth = ground_material.depth,
        .bumps = .{ .by_distance = .{ .wavelength = ground_material.bumps_wavelength, .magnitude = ground_material.bumps_magnitude } },
        .slowdown = slowdownOf(ground_material.slowdown[0]),
        .loose = loose,
        .tyre_class = ground_material.simulation.tyre_code,
        .ellipsoid = ground_material.ellipsoid,
        .wall_slowdown = slowdownOf(ground_material.slowdown[1]),
        .edge_slowdown = slowdownOf(ground_material.slowdown[2]),
        .wear = ground_material.wear_multiple,
        .dirt_buildup = ground_material.dirt_buildup,
        .roughness = ground_material.roughness,
    };
}

fn slowdownTo(slowdown: material_model.Slowdown) ground_model.Slowdown {
    return .{ .factor = slowdown.amount, .minimum_speed = slowdown.from_speed, .full_speed = slowdown.full_speed };
}

fn slowdownOf(slowdown: ground_model.Slowdown) material_model.Slowdown {
    return .{ .from_speed = slowdown.minimum_speed, .full_speed = slowdown.full_speed, .amount = slowdown.factor };
}

// the files are ZON: a Car (its tyre compounds inside the wheels), and a list of Material
pub const save = @import("../zon.zig").save;
pub const load = @import("../zon.zig").load;
