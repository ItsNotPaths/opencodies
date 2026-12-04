// The friction-circle tyre step on the made-up hatch (sim/data/cars/hatch.zon): what the car and its parts must do.
const std = @import("std");
const d3 = @import("d3");
const data = @import("data");

const sim = d3.sim;
const Car = d3.Car;
const V3 = d3.vec.V3;
const expect = std.testing.expect;
const expectApproxEqAbs = std.testing.expectApproxEqAbs;
const allocator = std.testing.allocator;

const hatch = sim.default_car;
var files: std.heap.ArenaAllocator = .init(std.heap.page_allocator); // parsed test data, kept until exit

// on flat made-up tarmac
fn settled() !sim.Sim {
    var state: sim.Sim = .{};
    state.level.plane_material = tarmac();
    for (0..100) |_| try expect(sim.sim_step(&state, &.{}, sim.d3_dt));
    return state;
}

fn tarmac() d3.material.Material {
    const materials = d3.zon.parse([]d3.material.Material, allocator, files.allocator(), data.materials) catch unreachable;
    return materials[d3.material.find(materials, "TSD*".*).?];
}

test "the car settles on its springs" {
    var state = try settled();
    const height = state.game.d3.body.position[2];
    for (0..25) |_| try expect(sim.sim_step(&state, &.{}, sim.d3_dt));
    const body = state.game.d3.body;
    try expectApproxEqAbs(height, body.position[2], 1e-3);
    try expectApproxEqAbs(0, body.velocity[2], 5e-3); // the tyre springs keep a small beat
    try expectApproxEqAbs(0, body.position[0], 1e-3);
    try expect(body.position[2] > 0.3 and body.position[2] < 0.45); // on its wheels: the hubs 0.07 m under the body, radius 0.32 m
}

test "uneven substeps settle the car at the same height as even ones" {
    var even: sim.Sim = .{};
    even.level.plane_material = tarmac();
    even.car.substep_jitter = null;
    for (0..100) |_| try expect(sim.sim_step(&even, &.{}, sim.d3_dt));
    try expectApproxEqAbs((try settled()).game.d3.body.position[2], even.game.d3.body.position[2], 1e-4);
}

test "full throttle in 1st drives forward" {
    var state = try settled();
    for (0..50) |_| try expect(sim.sim_step(&state, &.{ .throttle = 1, .gear = 1 }, sim.d3_dt));
    const velocity = state.game.d3.body.velocity;
    const forward = -velocity[1];
    try expect(forward > 5 and @abs(velocity[0]) < 0.03 * forward);
}

test "the car rests on a mesh and reports its surface" {
    var state: sim.Sim = .{};
    try state.level.setTrack(try d3.mesh.Mesh.testQuad(allocator));
    defer state.level.deinit();
    const flat = (try settled()).game.d3.body.position[2];
    for (0..100) |_| try expect(sim.sim_step(&state, &.{}, sim.d3_dt));
    try expectApproxEqAbs(flat, state.game.d3.body.position[2], 5e-3);
}

test "the clutch drags the mean wheel spin toward the crank" {
    var step_state = std.mem.zeroes(d3.force.Step);
    step_state.ratio = d3.drivetrain.ratio(hatch, 2);
    step_state.clutch_cap = d3.drivetrain.clutchCap(hatch, 2, 0);
    step_state.engine_rate = 500;
    for (0..200) |_| d3.drivetrain.clutch(hatch, &step_state, 0.001);
    var mean: f32 = 0;
    for (step_state.wheels) |wheel| mean += wheel.spin / 4;
    try std.testing.expectApproxEqRel(step_state.engine_rate * step_state.ratio, mean, 1e-3);
}

test "a spring at travel 0 carries its static load" {
    const fitted = hatch.wheels[0];
    var wheel_step = std.mem.zeroes(d3.force.WheelStep);
    wheel_step.rebound_ratio = 1;
    const linear = fitted.spring.linear;
    try std.testing.expectApproxEqRel(-linear.rate * linear.preload, d3.suspension.strutForce(fitted, wheel_step, 0), 1e-6);
}

test "a small steer turns both fronts the same way, the inner wheel more" {
    var wheels: [4]d3.force.Wheel = @splat(d3.force.Wheel{});
    for (0..50) |_| d3.steering.update(hatch, &wheels, -0.2, 20, 0.01);
    try expect(wheels[2].steer < 0 and wheels[3].steer < wheels[2].steer);
    try std.testing.expectEqual(@as(f32, 0), wheels[0].steer);
}

test "the grip weight follows its slope in each band of static loads" {
    const gains = hatch.tyre_grip_by_load.?;
    try expectApproxEqAbs(1 + 0.5 * gains[0], d3.tyre.gripWeight(hatch, 1.5), 1e-6);
    try expectApproxEqAbs(1 + gains[0] + gains[1], d3.tyre.gripWeight(hatch, 3), 1e-6);
    try expectApproxEqAbs(1 + gains[0] + 2 * gains[1] + 2 * gains[2], d3.tyre.gripWeight(hatch, 6), 1e-6);
    var round = hatch;
    round.tyre_grip_by_load = null;
    try std.testing.expectEqual(@as(f32, 1), d3.tyre.gripWeight(round, 3));
}

test "a leaning tyre's lowest edge sits below a round tyre's; a round tyre has none" {
    const fitted = hatch.wheels[2];
    try expect(d3.tyre.contactOffset(fitted, 0) < 0);
    var round = fitted;
    round.visual_camber = null;
    try std.testing.expectEqual(@as(f32, 0), d3.tyre.contactOffset(round, 0));
}

test "full throttle gives the curve's power over the speed; a closed throttle brakes, more off idle" {
    const curve = hatch.engine.curve.power;
    const rate = 12 * curve.step;
    try std.testing.expectApproxEqRel(curve.table[12] / curve.divisor / rate, d3.engine.torque(hatch, rate, 1, false), 1e-6);
    try expect(d3.engine.torque(hatch, 300, 0, false) < d3.engine.torque(hatch, 200, 0, false));
    try expect(d3.engine.torque(hatch, 200, 0, false) < 0);
    try std.testing.expectEqual(@as(f32, 0), d3.engine.torque(hatch, 720, 1, false) - d3.engine.torque(hatch, 720, 0, false));
}

test "the hull pushes a sunk car out and stops its fall" {
    var track = try d3.mesh.Mesh.testQuad(allocator);
    defer track.deinit();
    var state: d3.body.State = .{ .position = .{ 0, 0, -0.05 }, .axes = .{ .{ 1, 0, 0 }, .{ 0, 1, 0 }, .{ 0, 0, 1 } }, .velocity = .{ 2, 0, -3 }, .angular_velocity = @splat(0) };
    d3.chassis.step(hatch.rigid(), hatch.hull.?, &state, &track, 0.04);
    try expect(state.position[2] > -0.05); // the position pass lifts it
    try expect(state.velocity[2] > 0.5 and state.velocity[2] <= 1); // the depth term pushes at up to 1 m/s
    try expect(state.velocity[0] > 0 and state.velocity[0] < 2); // friction slows the slide
}

test "the world pushes a car sunk in the track out and stops its fall" {
    var world: d3.level.Level = .{};
    try world.setTrack(try d3.mesh.Mesh.testQuad(allocator));
    defer world.deinit();
    var state: d3.body.State = .{ .position = .{ 0, 0, -0.05 }, .axes = .{ .{ 1, 0, 0 }, .{ 0, 1, 0 }, .{ 0, 0, 1 } }, .velocity = .{ 2, 0, -3 }, .angular_velocity = @splat(0) };
    world.collide(hatch.rigid(), hatch.hull.?, &state, 0.04);
    try expect(state.position[2] > -0.05); // the position pass lifts it
    try expect(state.velocity[2] > 0.5 and state.velocity[2] <= 1.05); // the depth term pushes at about 1 m/s a contact
    try expect(state.velocity[0] > 0 and state.velocity[0] < 2); // friction slows the slide
}

test "a car that backs hard into a thin tall box keeps a finite state" {
    const materials = try d3.zon.parse([]d3.material.Material, allocator, files.allocator(), data.materials);
    var state: sim.Sim = .{};
    try state.level.setTrack(try groundAndPosts(materials, &.{.{ 0, -3 }}, 0.6));
    defer state.level.deinit();
    for (0..300) |_| {
        try expect(sim.sim_step(&state, &.{ .throttle = 1, .steer = 0.3, .gear = 10 }, sim.d3_dt));
        const body = state.game.d3.body;
        for ([_]V3{ body.position, body.velocity, body.angular_velocity }) |vector| try expect(std.math.isFinite(@reduce(.Add, vector)));
    }
}

test "a car coasting into a thin post stops at it, up to 40 m/s" {
    const materials = try d3.zon.parse([]d3.material.Material, allocator, files.allocator(), data.materials);
    const cases = [_]struct { width: f32, offset: f32, speeds: []const f32 }{
        .{ .width = 0.6, .offset = 0, .speeds = &.{ 3, 8, 15, 25, 40 } },
        .{ .width = 0.2, .offset = 0, .speeds = &.{ 3, 15, 25, 40 } },
        .{ .width = 0.6, .offset = 0.4, .speeds = &.{ 15, 40 } },
    };
    for (cases) |case| for (case.speeds) |speed| {
        const run = try coastInto(materials, &.{.{ 0, 0 }}, case.width, case.offset, speed);
        errdefer std.debug.print("post {d} m, offset {d} m, {d} m/s: deepest {d} m, passed {}\n", .{ case.width, case.offset, speed, run.deepest, run.passed });
        try expect(!run.passed);
        try expect(run.deepest < 0.05); // the post's footprint in the hull's
    };
}

test "a car coasts between two thin posts narrower apart than it and stops at them" {
    const materials = try d3.zon.parse([]d3.material.Material, allocator, files.allocator(), data.materials);
    for ([_]f32{ 3, 15, 40 }) |speed| {
        const run = try coastInto(materials, &.{ .{ -0.75, 0 }, .{ 0.75, 0 } }, 0.3, 0, speed);
        try expect(!run.passed);
        try expect(run.deepest < 0.05);
    }
}

const Coast = struct { deepest: f32, passed: bool };

// the hatch settled at x = offset, y = 8, sent forward (-y) at speed with no input: how deep any post's footprint went
// into the hull's (x ±0.7, forward -1.85..1.95), m (< 0 apart), and whether the car's middle got past a post
fn coastInto(materials: []const d3.material.Material, posts: []const [2]f32, width: f32, offset: f32, speed: f32) !Coast {
    var state: sim.Sim = .{};
    try state.level.setTrack(try groundAndPosts(materials, posts, width));
    defer state.level.deinit();
    state.game.d3.body.position = .{ offset, 8, 0.39 };
    d3.force.rest(state.car, &state.game.d3);
    for (0..25) |_| try expect(sim.sim_step(&state, &.{}, sim.d3_dt));
    state.game.d3.body.velocity = -state.game.d3.body.axes[1] * @as(V3, @splat(speed));
    var result: Coast = .{ .deepest = -std.math.inf(f32), .passed = false };
    for (0..150) |_| {
        try expect(sim.sim_step(&state, &.{}, sim.d3_dt));
        const body = state.game.d3.body;
        for ([_]V3{ body.position, body.velocity, body.angular_velocity }) |vector| try expect(std.math.isFinite(@reduce(.Add, vector)));
        for (posts) |post| {
            const local = d3.vec.toBody(body.axes, V3{ post[0], post[1], 0 } - body.position);
            const forward = -local[1];
            const across = 0.7 + width / 2 - @abs(local[0]);
            const along = @min(forward + 1.85, 1.95 - forward) + width / 2;
            result.deepest = @max(result.deepest, @min(across, along));
            result.passed = result.passed or body.position[1] < post[1];
        }
    }
    return result;
}

// made-up tarmac with square posts of a width, 15 m tall, at xy: 12 triangles each, like a level's tree trunk
fn groundAndPosts(materials: []const d3.material.Material, positions: []const [2]f32, width: f32) !d3.mesh.Mesh {
    const road: u16 = @intCast(d3.material.find(materials, "TSD*".*).?);
    const post: u16 = @intCast(d3.material.find(materials, "DEFA".*).?);
    const faces = [6][4]u8{ .{ 0, 1, 5, 4 }, .{ 2, 6, 7, 3 }, .{ 0, 4, 6, 2 }, .{ 1, 3, 7, 5 }, .{ 0, 2, 3, 1 }, .{ 4, 5, 7, 6 } }; // outward: -y, +y, -x, +x, -z, +z
    var triangles: [4 * 12 + 2]d3.mesh.Triangle = undefined;
    var count: usize = 0;
    for (positions) |position| {
        const lower: V3 = .{ position[0] - width / 2, position[1] - width / 2, 0 };
        const upper: V3 = .{ position[0] + width / 2, position[1] + width / 2, 15 };
        var corners: [8]V3 = undefined;
        for (&corners, 0..) |*corner, index| corner.* = @select(f32, @Vector(3, bool){ index & 1 != 0, index & 2 != 0, index & 4 != 0 }, upper, lower);
        for (faces) |face| {
            triangles[count] = .fromCorners(.{ corners[face[0]], corners[face[1]], corners[face[2]] }, post);
            triangles[count + 1] = .fromCorners(.{ corners[face[0]], corners[face[2]], corners[face[3]] }, post);
            count += 2;
        }
    }
    triangles[count] = .fromCorners(.{ .{ -50, 50, 0 }, .{ -50, -50, 0 }, .{ 50, 50, 0 } }, road);
    triangles[count + 1] = .fromCorners(.{ .{ 50, 50, 0 }, .{ -50, -50, 0 }, .{ 50, -50, 0 } }, road);
    return d3.mesh.Mesh.init(allocator, triangles[0 .. count + 2], materials);
}

const fit: d3.longitudinal.Fit = .{ .idle_rate = 110, .efficiency = 0.9, .drag = 0.8, .rolling = 300, .friction_torque = 30, .friction_per_rate = 0.1, .brake_torque = 4900 };

test "the road model: a standing car stays, neutral loses only drag and rolling, lower gears brake more" {
    const car = d3.longitudinal.of(hatch, fit);
    try std.testing.expectEqual(@as(f32, 0), d3.longitudinal.step(car, .{}, 0, 0.01));
    try std.testing.expectEqual(@as(f32, 0), d3.longitudinal.step(car, .{ .brake = 1, .gear = 1 }, 0.01, 0.01));
    const speed: f32 = 30;
    const mass = car.mass + car.wheel_inertia / (car.wheel_radius * car.wheel_radius);
    try std.testing.expectApproxEqRel(-(car.drag * speed * speed + car.rolling) / mass, d3.longitudinal.acceleration(car, .{}, speed), 1e-5);
    const fifth = d3.longitudinal.acceleration(car, .{ .gear = 5 }, 30);
    try expect(d3.longitudinal.acceleration(car, .{ .gear = 3 }, 30) < fifth);
    try expect(fifth < d3.longitudinal.acceleration(car, .{}, 30));
}

test "the road model reaches a top speed in 5th" {
    const car = d3.longitudinal.of(hatch, fit);
    const input: sim.Input = .{ .throttle = 1, .gear = 5 };
    var speed: f32 = 20;
    for (0..120_000) |_| speed = d3.longitudinal.step(car, input, speed, 1.0 / 500.0);
    try expectApproxEqAbs(0, d3.longitudinal.acceleration(car, input, speed), 1e-3);
    try expect(speed > 40 and speed < 80);
}

test "the made-up car and surfaces load from their files" {
    const loaded = try d3.zon.parse(Car, allocator, files.allocator(), data.hatch);
    try std.testing.expectEqual(hatch.mass, loaded.mass);
    const materials = try d3.zon.parse([]d3.material.Material, allocator, files.allocator(), data.materials);
    try expect(d3.material.find(materials, "TSD*".*) != null);
}

// a JPAK with one entry, track.vcqtc, holding chunk
fn jpakOf(buffer: []u8, chunk: []const u8) []u8 {
    const name = "track.vcqtc\x00";
    const entry_at = 32;
    const name_at = entry_at + 32;
    const data_at = name_at + name.len;
    @memset(buffer[0..data_at], 0);
    std.mem.writeInt(u32, buffer[8..12], 1, .little);
    std.mem.writeInt(u32, buffer[entry_at..][0..4], name_at, .little);
    std.mem.writeInt(u32, buffer[entry_at + 4 ..][0..4], @intCast(chunk.len), .little);
    std.mem.writeInt(u32, buffer[entry_at + 8 ..][0..4], data_at, .little);
    @memcpy(buffer[name_at..][0..name.len], name);
    @memcpy(buffer[data_at..][0..chunk.len], chunk);
    return buffer[0 .. data_at + chunk.len];
}

// a chunk over 0..16 m: three vertices, one triangle of them in the material TSD*
fn oneTriangle() [52 + 4 + 24 + 4]u8 {
    var chunk: [52 + 4 + 24 + 4]u8 = @splat(0);
    for ([_]f32{ 0, 0, 0, 16, 1, 16 }, 0..) |value, index| std.mem.writeInt(u32, chunk[4 * index ..][0..4], @bitCast(value), .little);
    std.mem.writeInt(i32, chunk[24..28], -1, .little); // triangles
    std.mem.writeInt(i32, chunk[28..32], -3, .little); // vertices
    std.mem.writeInt(u32, chunk[32..36], 1, .little); // codes
    std.mem.writeInt(u32, chunk[36..40], 56, .little);
    std.mem.writeInt(u32, chunk[44..48], 80, .little);
    @memcpy(chunk[52..56], "TSD*");
    const half = 1 << 23;
    for ([_][2]u24{ .{ 0, 0 }, .{ half, 0 }, .{ 0, half } }, 0..) |corner, index| {
        std.mem.writeInt(u24, chunk[56 + 8 * index ..][0..3], corner[0], .big);
        std.mem.writeInt(u24, chunk[56 + 8 * index + 5 ..][0..3], corner[1], .big);
    }
    chunk[80..84].* = .{ 0, 0, 2, 1 }; // first vertex 0, slot 0, then +2 and +1: facing up
    return chunk;
}

fn loadTrack(bytes: []const u8) !d3.mesh.Mesh {
    const materials = try d3.zon.parse([]d3.material.Material, allocator, files.allocator(), data.materials);
    return d3.jpk.load(allocator, bytes, materials, .d3);
}

test "a track file: one triangle, its corners, its face up and its material" {
    var buffer: [256]u8 = undefined;
    const chunk = oneTriangle();
    var track = try loadTrack(jpakOf(&buffer, &chunk));
    defer track.deinit();
    try expect(track.triangles.len == 1);
    const triangle = track.triangles[0];
    try expectApproxEqAbs(-8, triangle.corners[1][1], 1e-6); // the file's z, forward: -y
    try expectApproxEqAbs(1, triangle.normal[2], 1e-6);
    try std.testing.expectEqualSlices(u8, "TSD*", &track.materials[triangle.material].code());
}

test "a broken track file is an error, never a crash" {
    var buffer: [256]u8 = undefined;
    try std.testing.expectError(error.Truncated, loadTrack(""));
    try std.testing.expectError(error.Truncated, loadTrack(buffer[0..31]));

    const good = oneTriangle();
    const file = jpakOf(&buffer, &good);
    std.mem.writeInt(u32, file[32 + 8 ..][0..4], 0xffff_fff0, .little); // the entry's start + size wraps a u32
    try std.testing.expectError(error.Truncated, loadTrack(file));

    var chunk = good;
    std.mem.writeInt(i32, chunk[24..28], 1, .little); // a count that is not negated
    try std.testing.expectError(error.BadCount, loadTrack(jpakOf(&buffer, &chunk)));
    std.mem.writeInt(i32, chunk[24..28], std.math.minInt(i32), .little);
    try std.testing.expectError(error.BadCount, loadTrack(jpakOf(&buffer, &chunk)));

    chunk = good;
    std.mem.writeInt(i32, chunk[28..32], -1000, .little); // more vertices than the chunk holds
    try std.testing.expectError(error.Truncated, loadTrack(jpakOf(&buffer, &chunk)));

    chunk = good;
    chunk[82] = 7; // a corner past the vertices
    try std.testing.expectError(error.BadTriangle, loadTrack(jpakOf(&buffer, &chunk)));

    try std.testing.expectError(error.Truncated, loadTrack(jpakOf(&buffer, good[0..51])));
}

fn expectVec(expected: V3, actual: V3, tolerance: f32) !void {
    inline for (0..3) |axis| try expectApproxEqAbs(expected[axis], actual[axis], tolerance);
}

const integrate = d3.integrate;
const identity: [3]V3 = .{ .{ 1, 0, 0 }, .{ 0, 1, 0 }, .{ 0, 0, 1 } };
const at_rest: d3.body.State = .{ .position = @splat(0), .axes = identity, .velocity = @splat(0), .angular_velocity = @splat(0) };
const no_impulse: integrate.Impulse = .{ .full = @splat(0), .weighted = @splat(0) };
const box: d3.body.Body = .{ .mass = 1000, .inertia = .{ 1700, 400, 2000 } };
const no_forces: integrate.Forces = .{ .acceleration = @splat(0), .angular_acceleration = @splat(0), .tyre_inertia = box.inertia, .contacts = &.{} };

test "free fall is exact for constant acceleration" {
    var forces = no_forces;
    forces.acceleration = .{ 0, 0, -9.81 };
    var state = at_rest;
    state.velocity = .{ 3, 0, 0 };
    for (0..25) |_| state = integrate.step(box, state, forces, 0.04);
    try expectVec(.{ 3, 0, -4.905 }, state.position, 1e-4);
    try expectVec(.{ 3, 0, -9.81 }, state.velocity, 1e-4);
}

test "pure spin keeps |w| and turns the axes" {
    const ball: d3.body.Body = .{ .mass = 1, .inertia = @splat(2) };
    var state = at_rest;
    state.angular_velocity = .{ 0, 0, std.math.pi / 2.0 };
    for (0..100) |_| state = integrate.step(ball, state, no_forces, 0.01);
    try expectApproxEqAbs(std.math.pi / 2.0, @sqrt(d3.vec.dot(state.angular_velocity, state.angular_velocity)), 1e-6);
    try expectVec(.{ -1, 0, 0 }, state.axes[1], 1e-5); // a quarter turn left about +z: back turns to the right, forward to the left
    try expectVec(.{ 0, 1, 0 }, state.axes[0], 1e-5);
}

test "impulse at the centre of mass only pushes" {
    const impulse: V3 = .{ 100, 0, 50 };
    const half: V3 = @splat(0.5);
    var forces = no_forces;
    forces.contacts = &.{.{ .point = @splat(0), .suspension = .{ .full = impulse, .weighted = impulse * half }, .lateral = no_impulse, .longitudinal = no_impulse, .across = no_impulse }};
    const state = integrate.step(box, at_rest, forces, 0.1);
    const mass: V3 = @splat(box.mass);
    try expectVec(impulse / mass, state.velocity, 1e-6);
    try expectVec(@as(V3, @splat(0.1)) * impulse * half / mass, state.position, 1e-6);
    try expectVec(@splat(0), state.angular_velocity, 0);
}

test "off-centre impulse spins by the matching inertia" {
    const impulse: V3 = .{ 0, 0, 100 };
    const at_nose: V3 = .{ 0, -2, 0 };
    var forces = no_forces;
    forces.tyre_inertia = .{ 3400, 400, 2000 };
    forces.contacts = &.{
        .{ .point = at_nose, .suspension = .{ .full = impulse, .weighted = impulse }, .lateral = no_impulse, .longitudinal = no_impulse, .across = no_impulse },
        .{ .point = at_nose, .suspension = no_impulse, .lateral = .{ .full = impulse, .weighted = impulse }, .longitudinal = no_impulse, .across = no_impulse },
    };
    const state = integrate.step(box, at_rest, forces, 0.01);
    try expectVec(.{ -200.0 / 1700.0 - 200.0 / 3400.0, 0, 0 }, state.angular_velocity, 1e-6);
}

// a quad's first triangle, corners (0,0,0) (1,0,0) (0,1,0), with a second on its edge (1,0,0)-(0,1,0) whose far corner
// sits at far: the marks of that shared edge on each
fn seamMarks(far: V3) ![2]d3.mesh.Edge {
    const Triangle = d3.mesh.Triangle;
    const triangles = [2]Triangle{
        .fromCorners(.{ .{ 0, 0, 0 }, .{ 1, 0, 0 }, .{ 0, 1, 0 } }, 0),
        .fromCorners(.{ .{ 0, 1, 0 }, .{ 1, 0, 0 }, far }, 0), // the shared corners the other way round
    };
    var mesh = try d3.mesh.Mesh.init(allocator, &triangles, &.{});
    defer mesh.deinit();
    try expect(mesh.triangles[0].edges[0] == .outer and mesh.triangles[0].edges[2] == .outer);
    return .{ mesh.triangles[0].edges[1], mesh.triangles[1].edges[0] };
}

test "an edge two faces share flat or hollow is a seam; a ridge, a lone edge and a face with no area are not" {
    try std.testing.expectEqual([2]d3.mesh.Edge{ .seam, .seam }, try seamMarks(.{ 1, 1, 0 })); // flat
    try std.testing.expectEqual([2]d3.mesh.Edge{ .seam, .seam }, try seamMarks(.{ 1, 1, 0.5 })); // hollow
    try std.testing.expectEqual([2]d3.mesh.Edge{ .outer, .outer }, try seamMarks(.{ 1, 1, -0.5 })); // ridge
    try std.testing.expectEqual([2]d3.mesh.Edge{ .seam, .seam }, try seamMarks(.{ 1, 1, -1e-4 })); // within the slope: flat
    const no_area = try seamMarks(.{ 0.5, 0.5, 0 }); // the far corner on the edge: no normal
    try expect(no_area[1] == .outer);
}

test "a ray straight down onto the quad, each face once" {
    var mesh = try d3.mesh.Mesh.testQuad(allocator);
    defer mesh.deinit();
    const hit = mesh.raycast(.{ 0.2, -0.2, 1 }, .{ 0.2, -0.2, -3 }).?;
    try expectApproxEqAbs(0.25, hit.fraction, 1e-7);
    try expectApproxEqAbs(1, hit.normal[2], 1e-6);
    try expect(mesh.raycast(.{ 60, 0, 1 }, .{ 60, 0, -3 }) == null);
    var buffer: [8]u32 = undefined;
    try std.testing.expectEqual(2, mesh.faces(.{ -60, -60, -1 }, .{ 60, 60, 1 }, &buffer).len);
}

test "game trig and pow near the libm values" {
    const math = d3.d3math;
    for ([_]f32{ -3, -0.5, 0, 1e-3, 0.3, 1.2, 7, 100 }) |angle| {
        try expectApproxEqAbs(@sin(angle), math.sin(angle), 1e-6);
        try expectApproxEqAbs(@cos(angle), math.cos(angle), 1e-6);
        const sine, const cosine = math.sinCos(angle);
        try expectApproxEqAbs(@sin(angle), sine, 2e-6);
        try expectApproxEqAbs(@cos(angle), cosine, 2e-6);
    }
    try std.testing.expectEqual(@as(f32, 1), math.pow(1, 1.3));
    try std.testing.expectApproxEqRel(std.math.pow(f32, 0.37, 1.3), math.pow(0.37, 1.3), 1e-6);
}

test "a cube corner above a triangle: the corner and the point under it" {
    const cube = [_]V3{ .{ 0, 0, 1 }, .{ 1, 0, 1 }, .{ 0, 0, 2 }, .{ 1, 0, 2 }, .{ 0, -1, 1 }, .{ 1, -1, 1 }, .{ 0, -1, 2 }, .{ 1, -1, 2 } };
    const triangle = [_]V3{ .{ -5, 5, 0 }, .{ 5, 5, 0 }, .{ 0, -5, 0 } };
    const closest = d3.gjk.closest(&triangle, &cube);
    try expectApproxEqAbs(1, closest.distance, 1e-5);
    try expectApproxEqAbs(0, closest.first[2], 1e-5);
    try expectApproxEqAbs(1, closest.second[2], 1e-5);
}

test "edge against edge, and overlap" {
    const lower_edge = [_]V3{ .{ -1, 0, 0 }, .{ 1, 0, 0 } };
    const upper_edge = [_]V3{ .{ 0, 1, 2 }, .{ 0, -1, 2 } };
    try expectApproxEqAbs(2, d3.gjk.closest(&lower_edge, &upper_edge).distance, 1e-5);
    const triangle = [_]V3{ .{ 0, 1, -1 }, .{ 0, 1, 1 }, .{ 0, -1, 0 } };
    try expectApproxEqAbs(0, d3.gjk.closest(&lower_edge, &triangle).distance, 1e-5);
}

test "flat ground under a level mount" {
    const ground = d3.ground;
    const wheel: ground.Wheel = .{ .x = 0.8, .ray_top = 0.3, .travel_minimum = -0.15 };
    const gain: d3.bumps.Gain = .{ .surface_factor = 0, .amplification = 1 };
    const probe: ground.Probe = .{ .mount = .{ 0, 0, 0.05 }, .axes = identity, .axis = identity[2], .air = 0, .last = 0 };
    try expectApproxEqAbs(-0.05, ground.query(wheel, gain, .{ .planes = .{} }, 0, probe, 0, 20).height, 1e-6);
    const holes: [4]ground.Plane = @splat(.{ .normal = @splat(0) });
    try std.testing.expectEqual(ground.none, ground.query(wheel, gain, .{ .planes = .{ .each = holes } }, 0, probe, 0, 20).height);
}

test "road noise stays in its range and repeats every 256 wavelengths" {
    const gain: d3.bumps.Gain = .{ .surface_factor = 1, .amplification = 1 };
    const unit: @FieldType(d3.material.Bumps, "by_time") = .{ .wavelength = 1, .magnitude = 128, .contact_share = 0, .car_share = 1 }; // the noise itself
    for (0..200) |index| {
        const time = @as(f32, @floatFromInt(index)) * 0.375;
        const height = d3.bumps.height(gain, unit, 3, time, 10);
        try expect(height >= -128 and height <= 127);
        try std.testing.expectEqual(height, d3.bumps.height(gain, unit, 3, time + 256, 10));
    }
}
