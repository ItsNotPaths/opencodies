// Rollback on the made-up hatch (sim/data/cars/hatch.zon): a restored car runs the same bits as the original, and
// the hash tells states apart by their bits only.
const std = @import("std");
const rollback = @import("rollback");
const data = @import("data");

const sim = rollback.sim;
const mesh = rollback.mesh;
const dt = sim.d3_dt;
const expect = std.testing.expect;
const allocator = std.testing.allocator;

const wall_ahead = 30; // m ahead of the start, along -y
const before = 50; // steps before the snapshot
const steps = 100; // after it

const Snap = [sim.d3_snapshot_size]u8;
const Trace = [steps][2]Snap; // each step, up to two cars
var files: std.heap.ArenaAllocator = .init(std.heap.page_allocator); // parsed test data, kept until exit

// flat tarmac, a wall across the way ahead
fn onLevel(car: *sim.Sim) !void {
    const Triangle = mesh.Triangle;
    const triangles = [4]Triangle{
        .fromCorners(.{ .{ -50, 50, 0 }, .{ -50, -50, 0 }, .{ 50, 50, 0 } }, 0),
        .fromCorners(.{ .{ 50, 50, 0 }, .{ -50, -50, 0 }, .{ 50, -50, 0 } }, 0),
        .fromCorners(.{ .{ -50, -wall_ahead, 0 }, .{ -50, -wall_ahead, 5 }, .{ 50, -wall_ahead, 0 } }, 0),
        .fromCorners(.{ .{ 50, -wall_ahead, 0 }, .{ -50, -wall_ahead, 5 }, .{ 50, -wall_ahead, 5 } }, 0),
    };
    try car.level.setTrack(try mesh.Mesh.init(sim.allocator, &triangles, &.{try tarmac()}));
    try expect(car.fitLevel());
}

fn tarmac() !rollback.material.Material {
    const materials = try rollback.zon.parse([]rollback.material.Material, allocator, files.allocator(), data.materials);
    return materials[rollback.material.find(materials, "TSD*".*).?];
}

// car 0 drives with varied inputs, car 1 stays parked
fn input(step: usize, car: usize) sim.Input {
    if (car > 0) return .{};
    return .{
        .steer = if (step % 30 < 15) 0.1 else -0.1,
        .throttle = if (step % 25 == 24) 0 else 1,
        .brake = if (step % 40 == 39) 0.5 else 0,
        .gear = if (step < 40) 1 else 2,
        .handbrake = step % 70 == 69,
    };
}

const Seen = struct { reach: f32 = -std.math.inf(f32), hits: usize = 0 }; // reach: car 0's farthest along -y

// steps from..from+n: each car, then car against car
fn drive(cars: []const *sim.Sim, from: usize, count: usize, trace: ?*Trace) !Seen {
    var list: [2]?*sim.Sim = undefined;
    for (cars, 0..) |car, car_index| list[car_index] = car;
    var seen: Seen = .{};
    for (from..from + count, 0..) |step, step_index| {
        for (cars, 0..) |car, car_index| try expect(sim.sim_step(car, &input(step, car_index), dt));
        try expect(rollback.fork.sim_collide_cars(&list, @intCast(cars.len), dt));
        var hit: [1]rollback.Hit = undefined;
        var hit_count: u32 = undefined;
        try expect(rollback.fork.sim_hits(&hit, 1, &hit_count));
        seen.hits += hit_count;
        seen.reach = @max(seen.reach, -cars[0].game.d3.body.position[1]);
        if (trace) |recording| for (cars, 0..) |car, car_index| try expect(sim.sim_snapshot(car, &recording[step_index][car_index], (&recording[step_index][car_index]).len));
    }
    return seen;
}

// a run from the start, a snapshot after `before` steps, `steps` more; then the same steps again from the snapshot,
// on the cars and on fresh ones of the same car and level: the same bits every step
fn replays(cars: []const *sim.Sim, fresh: []const *sim.Sim) !Seen {
    _ = try drive(cars, 0, before, null);
    var snaps: [2]Snap = undefined;
    for (cars, 0..) |car, car_index| try expect(sim.sim_snapshot(car, &snaps[car_index], (&snaps[car_index]).len));
    const first = try allocator.create(Trace);
    defer allocator.destroy(first);
    const again = try allocator.create(Trace);
    defer allocator.destroy(again);
    first.* = std.mem.zeroes(Trace);
    const seen = try drive(cars, before, steps, first);
    for (&[_][]const *sim.Sim{ cars, fresh }) |run| {
        again.* = std.mem.zeroes(Trace);
        for (run, 0..) |car, car_index| try expect(sim.sim_restore(car, &snaps[car_index], (&snaps[car_index]).len));
        _ = try drive(run, before, steps, again);
        for (first, again) |first_step, again_step| try std.testing.expectEqualSlices(u8, std.mem.asBytes(&first_step), std.mem.asBytes(&again_step));
    }
    return seen;
}

fn hashOf(car: *const sim.Sim) !u64 {
    var hash: u64 = undefined;
    try expect(sim.sim_hash(car, &hash));
    return hash;
}

fn hatchOnLevel() !sim.Sim {
    var car: sim.Sim = .{};
    try onLevel(&car);
    return car;
}

test "a restored car runs the same bits, into a wall" {
    var car = try hatchOnLevel();
    defer car.level.deinit();
    var fresh = try hatchOnLevel();
    defer fresh.level.deinit();
    const seen = try replays(&.{&car}, &.{&fresh});
    const nose = wall_ahead - 1.95; // m, the hatch's centre with its nose at the wall
    try expect(seen.reach > nose - 0.3 and seen.reach < nose); // the hull met the wall and held
}

test "two cars restored together run the same bits through a hit" {
    var first_car = try hatchOnLevel();
    defer first_car.level.deinit();
    var second_car = try hatchOnLevel();
    defer second_car.level.deinit();
    second_car.game.d3.body.position[1] = -22; // a runs into it after the snapshot and pushes it into the wall
    var fresh: [2]sim.Sim = .{ try hatchOnLevel(), try hatchOnLevel() };
    defer for (&fresh) |*fresh_car| fresh_car.level.deinit();
    fresh[1].game.d3.body.position[1] = -22;
    const seen = try replays(&.{ &first_car, &second_car }, &.{ &fresh[0], &fresh[1] });
    try expect(seen.hits > 0);
}

test "the same state by another route has the same hash" {
    var stepped = try hatchOnLevel();
    defer stepped.level.deinit();
    var restored = try hatchOnLevel();
    defer restored.level.deinit();
    const start = try hashOf(&stepped);
    _ = try drive(&.{&stepped}, 0, before, null);
    var snap: Snap = undefined;
    try expect(sim.sim_snapshot(&stepped, &snap, (&snap).len));
    try expect(sim.sim_restore(&restored, &snap, (&snap).len));
    try expect(try hashOf(&stepped) != start);
    try std.testing.expectEqual(try hashOf(&stepped), try hashOf(&restored));
    _ = try drive(&.{&stepped}, before, 10, null);
    _ = try drive(&.{&restored}, before, 10, null);
    try std.testing.expectEqual(try hashOf(&stepped), try hashOf(&restored));
}

test "1 ulp in any position or velocity component changes the hash" {
    var car = try hatchOnLevel();
    defer car.level.deinit();
    _ = try drive(&.{&car}, 0, before, null);
    const base = try hashOf(&car);
    const body = &car.game.d3.body;
    for ([_]*rollback.vec.V3{ &body.position, &body.velocity, &body.angular_velocity }) |vector| inline for (0..3) |lane| {
        const was = vector[lane];
        vector[lane] = @bitCast(@as(u32, @bitCast(was)) + 1);
        try expect(try hashOf(&car) != base);
        vector[lane] = was;
    };
    try std.testing.expectEqual(base, try hashOf(&car));
}

test "leftover memory in a vector's padding lane does not change the hash" {
    var car = try hatchOnLevel();
    defer car.level.deinit();
    _ = try drive(&.{&car}, 0, before, null);
    const base = try hashOf(&car);
    for (&car.game.d3.body.axes) |*axis| @memset(std.mem.asBytes(axis)[12..], 0xab);
    try std.testing.expectEqual(base, try hashOf(&car));
}

test "a packed value loads back every field: enums, bools, vectors, arrays, the bits of a nan" {
    const Kind = enum(u8) { first, second, third };
    const Packed = struct { kind: Kind, flag: bool, lanes: rollback.vec.V3, counts: [2]i32, ratio: f32, kinds: [2]Kind };
    const nan_bits: u32 = 0x7fc0_1234;
    const source: Packed = .{ .kind = .third, .flag = true, .lanes = .{ 1, -2, 3.5 }, .counts = .{ -7, 1 << 30 }, .ratio = @bitCast(nan_bits), .kinds = .{ .second, .third } };
    var bytes: [rollback.pack.packedSize(Packed)]u8 = undefined;
    var cursor: [*]u8 = &bytes;
    rollback.pack.move(&source, &cursor, .save);
    try std.testing.expectEqual(bytes.len, cursor - @as([*]u8, &bytes));
    var loaded: Packed = .{ .kind = .first, .flag = false, .lanes = @splat(0), .counts = .{ 0, 0 }, .ratio = 0, .kinds = .{ .first, .first } };
    var reader: [*]const u8 = &bytes;
    rollback.pack.move(&loaded, &reader, .load);
    try expect(loaded.kind == .third and loaded.flag and loaded.kinds[0] == .second and loaded.kinds[1] == .third);
    try expect(@reduce(.And, loaded.lanes == source.lanes));
    try expect(loaded.counts[0] == -7 and loaded.counts[1] == 1 << 30);
    try expect(@as(u32, @bitCast(loaded.ratio)) == nan_bits);
}
