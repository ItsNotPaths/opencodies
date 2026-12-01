// The friction-circle tyre step on the made-up hatch (sim/data/cars/hatch.zon): what the car and its parts must do.
const std = @import("std");
const d3 = @import("d3");
const data = @import("data");

const sim = d3.sim;
const Car = d3.Car;
const V3 = d3.vec.V3;
const expect = std.testing.expect;
const approx = std.testing.expectApproxEqAbs;
const gpa = std.testing.allocator;

const hatch = sim.default_car;
var files: std.heap.ArenaAllocator = .init(std.heap.page_allocator); // parsed test data, kept until exit

// on flat made-up tarmac
fn settled() sim.Sim {
    var s: sim.Sim = .{};
    s.world.plane_material = tarmac();
    for (0..100) |_| sim.sim_step(&s, &.{}, sim.d3_dt);
    return s;
}

fn tarmac() d3.material.Material {
    const all = d3.zon.parse([]d3.material.Material, gpa, files.allocator(), data.materials) catch unreachable;
    return all[d3.material.find(all, "TSD*".*).?];
}

test "the car settles on its springs" {
    var s = settled();
    const height = s.game.d3.body.pos[1];
    for (0..25) |_| sim.sim_step(&s, &.{}, sim.d3_dt);
    const b = s.game.d3.body;
    try approx(height, b.pos[1], 1e-3);
    try approx(0, b.vel[1], 5e-3); // the tyre springs keep a small beat
    try approx(0, b.pos[0], 1e-3);
    try expect(b.pos[1] > 0.3 and b.pos[1] < 0.45); // on its wheels: the hubs 0.07 m under the body, radius 0.32 m
}

test "uneven substeps settle the car at the same height as even ones" {
    var even: sim.Sim = .{};
    even.world.plane_material = tarmac();
    even.car.substep_jitter = null;
    for (0..100) |_| sim.sim_step(&even, &.{}, sim.d3_dt);
    try approx(settled().game.d3.body.pos[1], even.game.d3.body.pos[1], 1e-4);
}

test "full throttle in 1st drives forward" {
    var s = settled();
    for (0..50) |_| sim.sim_step(&s, &.{ .throttle = 1, .gear = 1 }, sim.d3_dt);
    const v = s.game.d3.body.vel;
    try expect(v[2] > 5 and @abs(v[0]) < 0.03 * v[2]);
}

test "the car rests on a mesh and reports its surface" {
    var s: sim.Sim = .{};
    s.world.track = try d3.mesh.Mesh.testQuad(gpa);
    defer s.world.track.?.deinit();
    const flat = settled().game.d3.body.pos[1];
    for (0..100) |_| sim.sim_step(&s, &.{}, sim.d3_dt);
    try approx(flat, s.game.d3.body.pos[1], 5e-3);
}

test "the clutch drags the mean wheel spin toward the crank" {
    var st = std.mem.zeroes(d3.force.Step);
    st.ratio = d3.drivetrain.ratio(hatch, 2);
    st.clutch_cap = d3.drivetrain.clutchCap(hatch, 2, 0);
    st.engine_rate = 500;
    for (0..200) |_| d3.drivetrain.clutch(hatch, &st, 0.001);
    var mean: f32 = 0;
    for (st.wheels) |w| mean += w.spin / 4;
    try std.testing.expectApproxEqRel(st.engine_rate * st.ratio, mean, 1e-3);
}

test "a spring at travel 0 carries its static load" {
    const p = hatch.wheels[0];
    var w = std.mem.zeroes(d3.force.WheelStep);
    w.rebound_ratio = 1;
    const s = p.spring.linear;
    try std.testing.expectApproxEqRel(-s.rate * s.preload, d3.suspension.strutForce(p, w, 0), 1e-6);
}

test "a small steer turns both fronts the same way, the inner wheel more" {
    var wheels: [4]d3.force.Wheel = @splat(d3.force.Wheel{});
    for (0..50) |_| d3.steering.update(hatch, &wheels, -0.2, 20, 0.01);
    try expect(wheels[2].steer < 0 and wheels[3].steer < wheels[2].steer);
    try std.testing.expectEqual(@as(f32, 0), wheels[0].steer);
}

test "the grip weight follows its slope in each band of static loads" {
    const g = hatch.tyre_grip_by_load.?;
    try approx(1 + 0.5 * g[0], d3.tyre.gripWeight(hatch, 1.5), 1e-6);
    try approx(1 + g[0] + g[1], d3.tyre.gripWeight(hatch, 3), 1e-6);
    try approx(1 + g[0] + 2 * g[1] + 2 * g[2], d3.tyre.gripWeight(hatch, 6), 1e-6);
    var round = hatch;
    round.tyre_grip_by_load = null;
    try std.testing.expectEqual(@as(f32, 1), d3.tyre.gripWeight(round, 3));
}

test "a leaning tyre's lowest edge sits below a round tyre's; a round tyre has none" {
    const p = hatch.wheels[2];
    try expect(d3.tyre.contactOffset(p, 0) < 0);
    var round = p;
    round.visual_camber = null;
    try std.testing.expectEqual(@as(f32, 0), d3.tyre.contactOffset(round, 0));
}

test "full throttle gives the curve's power over the speed; a closed throttle brakes, more off idle" {
    const c = hatch.engine.curve.power;
    const rate = 12 * c.step;
    try std.testing.expectApproxEqRel(c.table[12] / c.divisor / rate, d3.engine.torque(hatch, rate, 1, false), 1e-6);
    try expect(d3.engine.torque(hatch, 300, 0, false) < d3.engine.torque(hatch, 200, 0, false));
    try expect(d3.engine.torque(hatch, 200, 0, false) < 0);
    try std.testing.expectEqual(@as(f32, 0), d3.engine.torque(hatch, 720, 1, false) - d3.engine.torque(hatch, 720, 0, false));
}

test "the hull pushes a sunk car out and stops its fall" {
    var t = try d3.mesh.Mesh.testQuad(gpa);
    defer t.deinit();
    var s: d3.body.State = .{ .pos = .{ 0, -0.05, 0 }, .axes = .{ .{ 1, 0, 0 }, .{ 0, 1, 0 }, .{ 0, 0, 1 } }, .vel = .{ 2, -3, 0 }, .angvel = @splat(0) };
    d3.chassis.step(hatch.rigid(), hatch.hull.?, &s, &t, 0.04);
    try expect(s.pos[1] > -0.05); // the position pass lifts it
    try expect(s.vel[1] > 0.5 and s.vel[1] <= 1); // the depth term pushes at up to 1 m/s
    try expect(s.vel[0] > 0 and s.vel[0] < 2); // friction slows the slide
}

test "a car that backs hard into a thin tall box keeps a finite state" {
    const ms = try d3.zon.parse([]d3.material.Material, gpa, files.allocator(), data.materials);
    var s: sim.Sim = .{};
    s.world.track = try groundAndPost(ms, .{ 0, -3 });
    defer s.world.track.?.deinit();
    for (0..300) |_| {
        sim.sim_step(&s, &.{ .throttle = 1, .steer = 0.3, .gear = 10 }, sim.d3_dt);
        const b = s.game.d3.body;
        for ([_]V3{ b.pos, b.vel, b.angvel }) |v| try expect(std.math.isFinite(@reduce(.Add, v)));
    }
}

// made-up tarmac with a 0.6 m square post, 15 m tall, at xz: 12 triangles like a level's tree trunk
fn groundAndPost(ms: []const d3.material.Material, xz: [2]f32) !d3.mesh.Mesh {
    const road: u16 = @intCast(d3.material.find(ms, "TSD*".*).?);
    const post: u16 = @intCast(d3.material.find(ms, "DEFA".*).?);
    const lo: V3 = .{ xz[0] - 0.3, 0, xz[1] - 0.3 };
    const hi: V3 = .{ xz[0] + 0.3, 15, xz[1] + 0.3 };
    var c: [8]V3 = undefined;
    for (&c, 0..) |*p, i| p.* = @select(f32, @Vector(3, bool){ i & 1 != 0, i & 2 != 0, i & 4 != 0 }, hi, lo);
    const faces = [6][4]u8{ .{ 0, 1, 5, 4 }, .{ 2, 6, 7, 3 }, .{ 0, 4, 6, 2 }, .{ 1, 3, 7, 5 }, .{ 0, 2, 3, 1 }, .{ 4, 5, 7, 6 } }; // outward: -y, +y, -x, +x, -z, +z
    var tris: [14]d3.mesh.Triangle = undefined;
    for (faces, 0..) |f, i| {
        tris[2 * i] = .fromCorners(.{ c[f[0]], c[f[1]], c[f[2]] }, post);
        tris[2 * i + 1] = .fromCorners(.{ c[f[0]], c[f[2]], c[f[3]] }, post);
    }
    tris[12] = .fromCorners(.{ .{ -50, 0, -50 }, .{ -50, 0, 50 }, .{ 50, 0, -50 } }, road);
    tris[13] = .fromCorners(.{ .{ 50, 0, -50 }, .{ -50, 0, 50 }, .{ 50, 0, 50 } }, road);
    return d3.mesh.Mesh.init(gpa, &tris, ms);
}

const fit: d3.longitudinal.Fit = .{ .idle_rate = 110, .eta = 0.9, .drag = 0.8, .rolling = 300, .friction_torque = 30, .friction_per_rate = 0.1, .brake_torque = 4900 };

test "the road model: a standing car stays, neutral loses only drag and rolling, lower gears brake more" {
    const car = d3.longitudinal.of(hatch, fit);
    try std.testing.expectEqual(@as(f32, 0), d3.longitudinal.step(car, .{}, 0, 0.01));
    try std.testing.expectEqual(@as(f32, 0), d3.longitudinal.step(car, .{ .brake = 1, .gear = 1 }, 0.01, 0.01));
    const v: f32 = 30;
    const m = car.mass + car.wheel_inertia / (car.wheel_radius * car.wheel_radius);
    try std.testing.expectApproxEqRel(-(car.drag * v * v + car.rolling) / m, d3.longitudinal.accel(car, .{}, v), 1e-5);
    const fifth = d3.longitudinal.accel(car, .{ .gear = 5 }, 30);
    try expect(d3.longitudinal.accel(car, .{ .gear = 3 }, 30) < fifth);
    try expect(fifth < d3.longitudinal.accel(car, .{}, 30));
}

test "the road model reaches a top speed in 5th" {
    const car = d3.longitudinal.of(hatch, fit);
    const input: sim.Input = .{ .throttle = 1, .gear = 5 };
    var v: f32 = 20;
    for (0..120_000) |_| v = d3.longitudinal.step(car, input, v, 1.0 / 500.0);
    try approx(0, d3.longitudinal.accel(car, input, v), 1e-3);
    try expect(v > 40 and v < 80);
}

test "the made-up car and surfaces load from their files" {
    const c = try d3.zon.parse(Car, gpa, files.allocator(), data.hatch);
    try std.testing.expectEqual(hatch.mass, c.mass);
    const ms = try d3.zon.parse([]d3.material.Material, gpa, files.allocator(), data.materials);
    try expect(d3.material.find(ms, "TSD*".*) != null);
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
    var c: [52 + 4 + 24 + 4]u8 = @splat(0);
    for ([_]f32{ 0, 0, 0, 16, 1, 16 }, 0..) |x, i| std.mem.writeInt(u32, c[4 * i ..][0..4], @bitCast(x), .little);
    std.mem.writeInt(i32, c[24..28], -1, .little); // triangles
    std.mem.writeInt(i32, c[28..32], -3, .little); // vertices
    std.mem.writeInt(u32, c[32..36], 1, .little); // codes
    std.mem.writeInt(u32, c[36..40], 56, .little);
    std.mem.writeInt(u32, c[44..48], 80, .little);
    @memcpy(c[52..56], "TSD*");
    const half = 1 << 23;
    for ([_][2]u24{ .{ 0, 0 }, .{ half, 0 }, .{ 0, half } }, 0..) |xz, k| {
        std.mem.writeInt(u24, c[56 + 8 * k ..][0..3], xz[0], .big);
        std.mem.writeInt(u24, c[56 + 8 * k + 5 ..][0..3], xz[1], .big);
    }
    c[80..84].* = .{ 0, 0, 2, 1 }; // first vertex 0, slot 0, then +2 and +1: facing up
    return c;
}

fn loadTrack(bytes: []const u8) !d3.mesh.Mesh {
    const ms = try d3.zon.parse([]d3.material.Material, gpa, files.allocator(), data.materials);
    return d3.jpk.load(gpa, bytes, ms, .d3);
}

test "a track file: one triangle, its corners, its face up and its material" {
    var buffer: [256]u8 = undefined;
    const chunk = oneTriangle();
    var track = try loadTrack(jpakOf(&buffer, &chunk));
    defer track.deinit();
    try expect(track.triangles.len == 1);
    const t = track.triangles[0];
    try approx(8, t.corners[1][2], 1e-6);
    try approx(1, t.normal[1], 1e-6);
    try std.testing.expectEqualSlices(u8, "TSD*", &track.materials[t.material].code());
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
    inline for (0..3) |k| try approx(expected[k], actual[k], tolerance);
}

const integrate = d3.integrate;
const identity: [3]V3 = .{ .{ 1, 0, 0 }, .{ 0, 1, 0 }, .{ 0, 0, 1 } };
const at_rest: d3.body.State = .{ .pos = @splat(0), .axes = identity, .vel = @splat(0), .angvel = @splat(0) };
const no_impulse: integrate.Impulse = .{ .full = @splat(0), .weighted = @splat(0) };
const box: d3.body.Body = .{ .mass = 1000, .inertia = .{ 1700, 2000, 400 } };
const no_forces: integrate.Forces = .{ .accel = @splat(0), .ang_accel = @splat(0), .tyre_inertia = box.inertia, .contacts = &.{} };

test "free fall is exact for constant acceleration" {
    var f = no_forces;
    f.accel = .{ 0, -9.81, 0 };
    var s = at_rest;
    s.vel = .{ 3, 0, 0 };
    for (0..25) |_| s = integrate.step(box, s, f, 0.04);
    try expectVec(.{ 3, -4.905, 0 }, s.pos, 1e-4);
    try expectVec(.{ 3, -9.81, 0 }, s.vel, 1e-4);
}

test "pure spin keeps |w| and turns the axes" {
    const ball: d3.body.Body = .{ .mass = 1, .inertia = @splat(2) };
    var s = at_rest;
    s.angvel = .{ 0, std.math.pi / 2.0, 0 };
    for (0..100) |_| s = integrate.step(ball, s, no_forces, 0.01);
    try approx(std.math.pi / 2.0, @sqrt(d3.vec.dot(s.angvel, s.angvel)), 1e-6);
    try expectVec(.{ 1, 0, 0 }, s.axes[2], 1e-5); // forward turns to right about +y
    try expectVec(.{ 0, 0, -1 }, s.axes[0], 1e-5);
}

test "impulse at the centre of mass only pushes" {
    const j: V3 = .{ 100, 0, 50 };
    const half: V3 = @splat(0.5);
    var f = no_forces;
    f.contacts = &.{.{ .point = @splat(0), .suspension = .{ .full = j, .weighted = j * half }, .lateral = no_impulse, .longitudinal = no_impulse, .across = no_impulse }};
    const s = integrate.step(box, at_rest, f, 0.1);
    const mass: V3 = @splat(box.mass);
    try expectVec(j / mass, s.vel, 1e-6);
    try expectVec(@as(V3, @splat(0.1)) * j * half / mass, s.pos, 1e-6);
    try expectVec(@splat(0), s.angvel, 0);
}

test "off-centre impulse spins by the matching inertia" {
    const j: V3 = .{ 0, 100, 0 };
    const at_nose: V3 = .{ 0, 0, 2 };
    var f = no_forces;
    f.tyre_inertia = .{ 3400, 2000, 400 };
    f.contacts = &.{
        .{ .point = at_nose, .suspension = .{ .full = j, .weighted = j }, .lateral = no_impulse, .longitudinal = no_impulse, .across = no_impulse },
        .{ .point = at_nose, .suspension = no_impulse, .lateral = .{ .full = j, .weighted = j }, .longitudinal = no_impulse, .across = no_impulse },
    };
    const s = integrate.step(box, at_rest, f, 0.01);
    try expectVec(.{ -200.0 / 1700.0 - 200.0 / 3400.0, 0, 0 }, s.angvel, 1e-6);
}

test "a ray straight down onto the quad, each face once" {
    var m = try d3.mesh.Mesh.testQuad(gpa);
    defer m.deinit();
    const h = m.raycast(.{ 0.2, 1, 0.2 }, .{ 0.2, -3, 0.2 }).?;
    try approx(0.25, h.t, 1e-7);
    try approx(1, h.normal[1], 1e-6);
    try expect(m.raycast(.{ 60, 1, 0 }, .{ 60, -3, 0 }) == null);
    var buffer: [8]d3.mesh.Triangle = undefined;
    try std.testing.expectEqual(2, m.faces(.{ -60, -1, -60 }, .{ 60, 1, 60 }, &buffer).len);
}

test "game trig and pow near the libm values" {
    const m = d3.d3math;
    for ([_]f32{ -3, -0.5, 0, 1e-3, 0.3, 1.2, 7, 100 }) |x| {
        try approx(@sin(x), m.sin(x), 1e-6);
        try approx(@cos(x), m.cos(x), 1e-6);
        const s, const c = m.sinCos(x);
        try approx(@sin(x), s, 2e-6);
        try approx(@cos(x), c, 2e-6);
    }
    try std.testing.expectEqual(@as(f32, 1), m.pow(1, 1.3));
    try std.testing.expectApproxEqRel(std.math.pow(f32, 0.37, 1.3), m.pow(0.37, 1.3), 1e-6);
}

test "a cube corner above a triangle: the corner and the point under it" {
    const cube = [_]V3{ .{ 0, 1, 0 }, .{ 1, 1, 0 }, .{ 0, 2, 0 }, .{ 1, 2, 0 }, .{ 0, 1, 1 }, .{ 1, 1, 1 }, .{ 0, 2, 1 }, .{ 1, 2, 1 } };
    const triangle = [_]V3{ .{ -5, 0, -5 }, .{ 5, 0, -5 }, .{ 0, 0, 5 } };
    const c = d3.gjk.closest(&triangle, &cube);
    try approx(1, c.distance, 1e-5);
    try approx(0, c.a[1], 1e-5);
    try approx(1, c.b[1], 1e-5);
}

test "edge against edge, and overlap" {
    const a = [_]V3{ .{ -1, 0, 0 }, .{ 1, 0, 0 } };
    const b = [_]V3{ .{ 0, 2, -1 }, .{ 0, 2, 1 } };
    try approx(2, d3.gjk.closest(&a, &b).distance, 1e-5);
    const c = [_]V3{ .{ 0, -1, -1 }, .{ 0, 1, -1 }, .{ 0, 0, 1 } };
    try approx(0, d3.gjk.closest(&a, &c).distance, 1e-5);
}

test "flat ground under a level mount" {
    const g = d3.ground;
    const wheel: g.Wheel = .{ .x = 0.8, .ray_top = 0.3, .travel_min = -0.15 };
    const gain: d3.bumps.Gain = .{ .surface_factor = 0, .amplification = 1 };
    const probe: g.Probe = .{ .mount = .{ 0, 0.05, 0 }, .axes = identity, .axis = identity[1], .air = 0, .last = 0 };
    try approx(-0.05, g.query(wheel, gain, .{ .planes = .{} }, 0, probe, 0, 20).height, 1e-6);
    const holes: [4]g.Plane = @splat(.{ .normal = @splat(0) });
    try std.testing.expectEqual(g.none, g.query(wheel, gain, .{ .planes = .{ .each = holes } }, 0, probe, 0, 20).height);
}

test "road noise stays in its range and repeats every 256 wavelengths" {
    const gain: d3.bumps.Gain = .{ .surface_factor = 1, .amplification = 1 };
    const unit: @FieldType(d3.material.Bumps, "by_time") = .{ .wavelength = 1, .magnitude = 128, .contact_share = 0, .car_share = 1 }; // the noise itself
    for (0..200) |k| {
        const time = @as(f32, @floatFromInt(k)) * 0.375;
        const n = d3.bumps.height(gain, unit, 3, time, 10);
        try expect(n >= -128 and n <= 127);
        try std.testing.expectEqual(n, d3.bumps.height(gain, unit, 3, time + 256, 10));
    }
}
