// The curve-table tyre step: what the tyre, the suspension and the car must do, on made-up cars
// (sim/data/cars/roadster.zon, wagon.zon).
const std = @import("std");
const fh = @import("fh");
const data = @import("data");
const tyre = fh.tyre;
const car = fh.car;
const V3 = fh.vec.V3;

const expect = std.testing.expect;
const expectApproxEqAbs = std.testing.expectApproxEqAbs;

// friction rises to 1 at sample 10 and falls to 0.9 at the end
fn shape() [tyre.samples]f32 {
    var values: [tyre.samples]f32 = undefined;
    for (&values, 0..) |*entry, sample_index| {
        const position: f32 = @floatFromInt(sample_index);
        entry.* = if (sample_index <= 10) position / 10 else 1 - 0.1 * (position - 10) / 89;
    }
    return values;
}

fn curves(max_slip: f32) tyre.Curves {
    return .{ .maximum_slip = max_slip, .loads = .{ 100, 10000 }, .load_cap = 20000, .scale = .{ 1.2, 0.9 }, .shape = .{ shape(), shape() } };
}

const lateral_table = tyre.table(curves(0.86));
const longitudinal_table = tyre.table(curves(1.1));
const front: tyre.Wheel = .{ .rear = false, .handbrake = false };
var files: std.heap.ArenaAllocator = .init(std.heap.page_allocator); // parsed test data, kept until exit

fn force(load: f32, velocity_longitudinal: f32, velocity_lateral: f32, velocity_slip: f32) tyre.Out {
    return tyre.friction(lateral_table, longitudinal_table, front, .{}, .{}, load, velocity_longitudinal, velocity_lateral, velocity_slip, 0, 0, 20);
}

test "a rolling tyre without slip has no force" {
    const result = force(4000, 20, 0, 0);
    try expectApproxEqAbs(0, result.longitudinal, 1e-3);
    try expectApproxEqAbs(0, result.lateral, 1e-3);
}

test "the tyre force works against the slip" {
    try expect(force(4000, 20, 0, 2).longitudinal < 0);
    try expect(force(4000, 20, 0, -2).longitudinal > 0);
    try expect(force(4000, 20, 1, 0).lateral < 0);
    try expect(force(4000, 20, -1, 0).lateral > 0);
}

test "pure slip at the peak gives the peak friction times the load" {
    const peak_slip_ratio = longitudinal_table.peak_slip[0] + (longitudinal_table.peak_slip[1] - longitudinal_table.peak_slip[0]) * (4000 - 100) / 9900.0;
    const result = force(4000, 20, 0, -peak_slip_ratio * 20);
    try expectApproxEqAbs(1, result.combined, 1e-3);
    try expectApproxEqAbs(result.longitudinal_maximum, result.longitudinal, 1);
}

test "combined slip shares one friction circle" {
    const both = force(4000, 20, 2, -2);
    const pure = force(4000, 20, 0, -2);
    try expect(@sqrt(both.longitudinal * both.longitudinal + both.lateral * both.lateral) <= both.longitudinal_maximum * 1.0001);
    try expect(@abs(both.longitudinal) < @abs(pure.longitudinal));
}

test "friction per load falls with load" {
    const light = force(1000, 20, 0, -2);
    const heavy = force(8000, 20, 0, -2);
    try expect(heavy.longitudinal / 8000 < light.longitudinal / 1000);
}

test "the load stops counting where load times friction peaks" {
    // scale 1.2 at 100 N to 0.9 at 10 kN: load x friction peaks near 19.9 kN, past it the force is flat
    try expectApproxEqAbs(force(25000, 20, 0, -2).longitudinal, force(30000, 20, 0, -2).longitudinal, 1e-3);
}

fn testCar() car.Params {
    const suspension_wheel = fh.suspension.Wheel{
        .hub = .{ 0, 0, 0 },
        .radius = 0.33,
        .spring = 40000,
        .free_travel = 0.08,
        .bump = 3000,
        .rebound = 4000,
        .bump_cap = 20000,
        .rebound_cap = 20000,
        .bump_stop = 200000,
        .bump_stop_damping = 2000,
        .maximum_stretch = -0.12,
        .maximum_compress = 0.1,
        .tyre_maximum_compress = 0.01,
        .unsprung = 40,
    };
    var wheels: [4]car.Wheel = undefined;
    const positions = [4][2]f32{ .{ -0.8, -1.3 }, .{ 0.8, -1.3 }, .{ -0.8, 1.3 }, .{ 0.8, 1.3 } };
    for (&wheels, positions, 0..) |*wheel, position, wheel_index| {
        var fitted = suspension_wheel;
        fitted.hub = .{ position[0], -position[1], 0 };
        wheel.* = .{ .suspension = fitted, .lateral = lateral_table, .longitudinal = longitudinal_table, .inertia = 1.2, .brake = 1, .handbrake = if (wheel_index < 2) 1 else 0, .steered = wheel_index >= 2 };
    }
    const diff: fh.drivetrain.Diff = .{ .ratio = 3.5, .acceleration_lock = 0, .deceleration_lock = 0, .full_lock_torque = 1, .full_lock_slip = 1 };
    return .{
        .mass = 1300,
        .inertia = .{ 2000, 600, 2300 },
        .wheels = wheels,
        .bars = .{ .{ .stiffness = 10000, .damping = 0 }, .{ .stiffness = 15000, .damping = 0 } },
        .engine = .{ .inertia = 0.2, .idle = 85, .torque = &.{ 150, 250, 300, 300, 280, 240 }, .step = 150, .redline = 700, .maximum_speed = 750, .maximum_power_speed = 650, .braking = 50, .braking_low = 1 },
        .revolution_limit = 720,
        .gearbox = box: {
            var gearbox_params: fh.gearbox.Params = .{ .gears = .{ 0, 3.4, 2.2, 0, 0, 0, 0, 0, 0, 0, -3.2 }, .top = 2, .shift_time = 0.2, .clutch_in = 10, .clutch_out = 10, .mode = .manual, .stall = 60, .idle = 85, .start = 300, .redline = 700 };
            fh.gearbox.shiftPoints(&gearbox_params);
            break :box gearbox_params;
        },
        .clutch_torque = 600,
        .line = .{ .gearbox_inertia = 0.05, .shaft_inertia = 0.02, .efficiency = 1 },
        .layout = .rear,
        .differentials = .{ diff, diff, diff },
        .final_drive = 3.5,
        .aerodynamics = .{ .forward_drag = 0.4, .vertical_drag = 0, .side_drag = .{ 0, 0 }, .downforce = .{ 0, 0 }, .zero_downforce_cosine = 0, .wings = .{ null, null } },
        .steering = .{ .maximum = 0.6, .lock = @splat(0.6), .rates = null },
    };
}

fn run(params: car.Params, state: *car.State, input: car.Input, seconds: f32) void {
    const frames: usize = @intFromFloat(seconds * 60);
    for (0..frames) |_| car.step(params, state, input, .{ .planes = .{} }, 1.0 / 60.0);
}

fn dropped() struct { parameters: car.Params, state: car.State } {
    const params = testCar();
    const pose: fh.body.State = .{ .position = .{ 0, 0, 0.4 }, .axes = .{ .{ 1, 0, 0 }, .{ 0, 1, 0 }, .{ 0, 0, 1 } }, .velocity = @splat(0), .angular_velocity = @splat(0) };
    return .{ .parameters = params, .state = car.rest(params, pose) };
}

test "the car settles on its springs and the wheels carry its weight" {
    var drop = dropped();
    run(drop.parameters, &drop.state, .{}, 3);
    var load: f32 = 0;
    for (drop.state.wheels) |wheel| load += wheel.load;
    try expectApproxEqAbs(drop.parameters.mass * fh.suspension.g, load, drop.parameters.mass * 0.05);
    try expectApproxEqAbs(0, drop.state.body.velocity[2], 0.01);
    for (drop.state.wheels) |wheel| try expect(wheel.travel.contact);
}

test "full throttle in first gear drives the car forward" {
    var drop = dropped();
    run(drop.parameters, &drop.state, .{ .gear = 1 }, 1);
    run(drop.parameters, &drop.state, .{ .throttle = 1 }, 2);
    try expect(-drop.state.body.velocity[1] > 5);
    try expectApproxEqAbs(0, drop.state.body.velocity[0], 0.2);
}

test "the brakes stop a moving car" {
    var drop = dropped();
    run(drop.parameters, &drop.state, .{}, 1);
    drop.state.body.velocity = .{ 0, -20, 0 };
    for (&drop.state.wheels) |*wheel| wheel.spin = 20.0 / 0.33;
    run(drop.parameters, &drop.state, .{ .brake = 1 }, 4);
    try expectApproxEqAbs(0, drop.state.body.velocity[1], 0.3);
}

test "steering left turns the car left" {
    var drop = dropped();
    run(drop.parameters, &drop.state, .{}, 1);
    drop.state.body.velocity = .{ 0, -15, 0 };
    for (&drop.state.wheels) |*wheel| wheel.spin = 15.0 / 0.33;
    run(drop.parameters, &drop.state, .{ .steer = -0.3 }, 1);
    try expect(drop.state.body.velocity[0] < -0.5);
}

test "front and all-wheel drive also drive the car forward" {
    for ([_]car.Layout{ .front, .all }) |layout| {
        var drop = dropped();
        drop.parameters.layout = layout;
        run(drop.parameters, &drop.state, .{ .gear = 1 }, 1);
        run(drop.parameters, &drop.state, .{ .throttle = 1 }, 2);
        try expect(-drop.state.body.velocity[1] > 5);
    }
}

test "in neutral the engine does not drive the wheels" {
    var drop = dropped();
    run(drop.parameters, &drop.state, .{}, 1);
    run(drop.parameters, &drop.state, .{ .throttle = 1 }, 1);
    try expectApproxEqAbs(0, drop.state.body.velocity[1], 0.05);
    try expect(drop.state.engine > drop.parameters.engine.idle);
}

const Loaded = struct { parameters: car.Params, state: car.State, record: fh.Car };

// a made-up car from its file, at rest
fn fromFile(text: [:0]const u8) !Loaded {
    const record = try fh.zon.parse(fh.Car, std.testing.allocator, files.allocator(), text);
    const params = try fh.spec.parameters(record);
    const pose: fh.body.State = .{ .position = .{ 0, 0, 0.35 }, .axes = .{ .{ 1, 0, 0 }, .{ 0, 1, 0 }, .{ 0, 0, 1 } }, .velocity = @splat(0), .angular_velocity = @splat(0) };
    return .{ .parameters = params, .state = car.rest(params, pose), .record = record };
}

fn roadster() !Loaded {
    return fromFile(data.roadster);
}

test "a car from its file sits at its ride height with its weight on the springs" {
    for ([_][:0]const u8{ data.roadster, data.wagon }) |text| try sitsAtRideHeight(text);
}

fn sitsAtRideHeight(text: [:0]const u8) !void {
    var loaded = try fromFile(text);
    run(loaded.parameters, &loaded.state, .{}, 3);
    var load: f32 = 0;
    for (loaded.state.wheels) |wheel| load += wheel.load;
    try expectApproxEqAbs(loaded.parameters.mass * fh.suspension.g, load, loaded.parameters.mass * 0.03);
    // the springs were set so that the hubs sit at ride height under the static load
    for (loaded.state.wheels, loaded.parameters.wheels) |wheel, fitted| try expectApproxEqAbs(fitted.suspension.hub[2], wheel.travel.z, 0.02);
    const on_front = loaded.state.wheels[2].load + loaded.state.wheels[3].load;
    try expectApproxEqAbs(loaded.record.front_weight.?, on_front / load, 0.03);
}

test "a car from its file accelerates, shifts up on its own and brakes to a stop" {
    for ([_][:0]const u8{ data.roadster, data.wagon }) |text| try accelerates(text);
}

fn accelerates(text: [:0]const u8) !void {
    var loaded = try fromFile(text);
    loaded.parameters.gearbox.mode = .automatic;
    fh.gearbox.shiftPoints(&loaded.parameters.gearbox);
    run(loaded.parameters, &loaded.state, .{ .gear = 1 }, 1);
    run(loaded.parameters, &loaded.state, .{ .throttle = 1 }, 10);
    const top = -loaded.state.body.velocity[1];
    try expect(top > 25); // about 100 km/h in 10 s
    try expect(loaded.state.box.gear >= 3);
    run(loaded.parameters, &loaded.state, .{ .brake = 1 }, 6);
    try expectApproxEqAbs(0, loaded.state.body.velocity[1], 0.5);
}

// a flat 100 m square of one material
fn square(material: fh.material.Material) !fh.mesh.Mesh {
    const Triangle = fh.mesh.Triangle;
    const quad = [2]Triangle{
        .fromCorners(.{ .{ -50, 50, 0 }, .{ -50, -50, 0 }, .{ 50, 50, 0 } }, 0),
        .fromCorners(.{ .{ 50, 50, 0 }, .{ -50, -50, 0 }, .{ 50, -50, 0 } }, 0),
    };
    return fh.mesh.Mesh.init(std.testing.allocator, &quad, &.{material});
}

// m/s lost in 1 s of full braking from 20 m/s
fn braking(track: *const fh.mesh.Mesh) !f32 {
    var loaded = try roadster();
    loaded.state.body.position[1] = 40;
    for (0..180) |_| car.step(loaded.parameters, &loaded.state, .{ .gear = 1 }, .{ .track = track }, 1.0 / 60.0);
    loaded.state.body.velocity = .{ 0, -20, 0 };
    for (&loaded.state.wheels, loaded.parameters.wheels) |*wheel, fitted| wheel.spin = 20 / fitted.suspension.radius;
    for (0..60) |_| car.step(loaded.parameters, &loaded.state, .{ .brake = 1 }, .{ .track = track }, 1.0 / 60.0);
    return 20 + loaded.state.body.velocity[1];
}

test "the surface's curve grip sets the tyre friction; another model's grip does not" {
    const name = fh.material.named("fh", "SNO+".*);
    const slippery: fh.material.Material = .{ .name = name, .depth = 0, .bumps = fh.material.smooth(.by_distance), .slowdown = .{}, .curve_grip = .{ .friction = 0.3, .off_road = 1, .peak_slip_angle = 0.7, .rear = 1, .handbrake = 0.5, .minimum_arcade = 0 } };
    const tarmac: fh.material.Material = .{ .name = fh.material.named("d3", "TSD*".*), .depth = 0, .bumps = fh.material.smooth(.by_time), .slowdown = .{}, .grip = 2 };
    var snow = try square(slippery);
    defer snow.deinit();
    var road = try square(tarmac);
    defer road.deinit();
    const on_snow = try braking(&snow);
    const on_road = try braking(&road);
    try expect(on_snow < 0.5 * on_road);
    try expect(on_road > 9.81 and on_road < 25); // the tyre's own grip without a curve grip: over 1 g with its extra grip, not twice that
}

fn drive(loaded: anytype, input: car.Input, seconds: f32) void {
    run(loaded.parameters, &loaded.state, input, seconds);
}

test "a manual box changes gear on request in 0.75 of the automatic times" {
    var loaded = try roadster();
    loaded.parameters.gearbox.mode = .manual;
    drive(&loaded, .{ .gear = 1 }, 1);
    drive(&loaded, .{ .gear = 1, .throttle = 1 }, 3);
    try std.testing.expectEqual(1, loaded.state.box.gear);
    const gearbox_params = loaded.parameters.gearbox;
    const clutch_in = 0.75 / gearbox_params.clutch_in; // s to open the clutch
    var elapsed: f32 = 0;
    while (loaded.state.box.gear != 2 and elapsed < 2) : (elapsed += 1.0 / 60.0) drive(&loaded, .{ .gear = 2, .throttle = 1 }, 1.0 / 60.0);
    try std.testing.expectEqual(2, loaded.state.box.gear);
    try expectApproxEqAbs(clutch_in + 0.75 * gearbox_params.shift_time, elapsed, 2.5 / 60.0);
}

test "with the clutch pedal: a launch, a shift, then the clutch dumped at idle in third stalls the engine for 2 s" {
    var loaded = try roadster();
    loaded.parameters.gearbox.mode = .clutch_pedal;
    drive(&loaded, .{ .gear = 1, .clutch = 1 }, 1);
    // launch: revs up, the pedal comes up over 1 s
    var elapsed: f32 = 0;
    while (elapsed < 1) : (elapsed += 1.0 / 60.0) drive(&loaded, .{ .gear = 1, .throttle = 0.7, .clutch = 1 - elapsed }, 1.0 / 60.0);
    drive(&loaded, .{ .gear = 1, .throttle = 1 }, 2);
    try expect(-loaded.state.body.velocity[1] > 5);
    try expect(loaded.state.box.phase != .stalled);
    // a shift with the pedal
    drive(&loaded, .{ .gear = 2, .clutch = 1 }, 0.5);
    drive(&loaded, .{ .gear = 2, .throttle = 1 }, 1);
    try std.testing.expectEqual(2, loaded.state.box.gear);
    // stop, third, pedal down, then let it up at once with no throttle
    drive(&loaded, .{ .gear = 2, .clutch = 1, .brake = 1 }, 4);
    drive(&loaded, .{ .gear = 3, .clutch = 1, .brake = 1 }, 1);
    try std.testing.expectEqual(3, loaded.state.box.gear);
    drive(&loaded, .{ .gear = 3 }, 0.5);
    try std.testing.expectEqual(.stalled, loaded.state.box.phase);
    try expectApproxEqAbs(0, loaded.state.body.velocity[1], 0.5);
    // the throttle does nothing while stalled; after 2 s, pedal down, in first, it pulls away again
    drive(&loaded, .{ .gear = 3, .throttle = 1 }, 1);
    try expectApproxEqAbs(0, loaded.state.body.velocity[1], 0.5);
    drive(&loaded, .{ .gear = 1, .clutch = 1 }, 2);
    elapsed = 0;
    while (elapsed < 1) : (elapsed += 1.0 / 60.0) drive(&loaded, .{ .gear = 1, .throttle = 0.7, .clutch = 1 - elapsed }, 1.0 / 60.0);
    drive(&loaded, .{ .gear = 1, .throttle = 1 }, 1);
    try expect(-loaded.state.body.velocity[1] > 3);
}
