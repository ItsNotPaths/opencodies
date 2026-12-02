// The world of a match on made-up hatches (sim/data/cars/hatch.zon): it runs the same physics as one Sim per car and
// sim_collide_cars, a restored world runs the same bits, and the C ABI refuses what it cannot do.
const std = @import("std");
const root = @import("world");
const data = @import("data");

const sim = root.sim;
const exports = root.exports;
const World = root.world.World;
const max_slots = root.world.max_slots;
const pack = root.pack;
const mesh = root.mesh;
const dt = sim.d3_dt;
const expect = std.testing.expect;

const hatch_path = "data/cars/hatch.zon";
const steps = 150;
var files: std.heap.ArenaAllocator = .init(std.heap.page_allocator); // parsed test data, kept until exit

// flat tarmac, a wall across +z at 30 m
fn level() !mesh.Mesh {
    const Triangle = mesh.Triangle;
    const materials = try root.zon.parse([]root.material.Material, std.testing.allocator, files.allocator(), data.materials);
    const triangles = [4]Triangle{
        .fromCorners(.{ .{ -50, 0, -50 }, .{ -50, 0, 50 }, .{ 50, 0, -50 } }, 0),
        .fromCorners(.{ .{ 50, 0, -50 }, .{ -50, 0, 50 }, .{ 50, 0, 50 } }, 0),
        .fromCorners(.{ .{ -50, 0, 30 }, .{ -50, 5, 30 }, .{ 50, 0, 30 } }, 0),
        .fromCorners(.{ .{ 50, 0, 30 }, .{ -50, 5, 30 }, .{ 50, 5, 30 } }, 0),
    };
    return mesh.Mesh.init(sim.allocator, &triangles, materials[root.material.find(materials, "TSD*".*).?..][0..1]);
}

// two hatches head on: slot 0 from z = 0 north, slot 3 from z = 14 south, 0.6 m apart across
const poses = [2]sim.State{
    .{ .position = .{ 0, 0.39, 0 }, .axes = .{ .{ 1, 0, 0 }, .{ 0, 1, 0 }, .{ 0, 0, 1 } }, .velocity = @splat(0), .angular_velocity = @splat(0) },
    .{ .position = .{ 0.6, 0.39, 14 }, .axes = .{ .{ -1, 0, 0 }, .{ 0, 1, 0 }, .{ 0, 0, -1 } }, .velocity = @splat(0), .angular_velocity = @splat(0) },
};
const taken = [2]usize{ 0, 3 };

fn input(step: usize, car: usize) sim.Input {
    return .{ .throttle = 1, .gear = 1 + @as(i32, @intCast(step / 60)), .steer = if (car == 0) 0.1 * @sin(@as(f32, @floatFromInt(step)) / 9) else 0 };
}

fn inputs(step: usize) [max_slots]sim.Input {
    var all: [max_slots]sim.Input = @splat(.{});
    for (taken, 0..) |slot, car| all[slot] = input(step, car);
    return all;
}

fn twoCars(world: *World) !void {
    try world.level.setTrack(try level());
    for (taken, poses) |slot, pose| try expect(exports.world_add_d3_car(world, @intCast(slot), hatch_path, &pose));
}

fn stateBytes(world: *const World, slot: usize) [sim.snapshot_size]u8 {
    var bytes: [sim.snapshot_size]u8 = undefined;
    var cursor: [*]u8 = &bytes;
    pack.move(&world.slots[slot].d3.state, &cursor, .save);
    return bytes;
}

test "the world runs the same bits as one Sim per car and sim_collide_cars, through a crash" {
    var world: World = .{};
    defer world.deinit();
    try twoCars(&world);
    var sims: [2]sim.Sim = .{ .{}, .{} };
    defer for (&sims) |*one| one.level.deinit();
    for (&sims, poses) |*one, pose| {
        try one.level.setTrack(try level());
        one.game.d3.body = sim.fromAbi(pose);
        root.force.rest(one.car, &one.game.d3);
    }
    var crashed = false;
    for (0..steps) |step| {
        const all = inputs(step);
        world.step(&all, dt);
        for (&sims, 0..) |*one, car| sim.sim_step(one, &input(step, car), dt);
        root.fork.sim_collide_cars(&[_]*sim.Sim{ &sims[0], &sims[1] }, 2, dt);
        for (&sims, taken) |*one, slot| {
            var expected: [sim.snapshot_size]u8 = undefined;
            sim.sim_snapshot(one, &expected);
            try expect(std.mem.eql(u8, &expected, &stateBytes(&world, slot)));
        }
        var hits: [8]root.Hit = undefined;
        const count = root.fork.sim_hits(&hits, hits.len);
        try expect(count == world.hit_count);
        for (hits[0..count], world.hits[0..count]) |hit, world_hit| {
            try expect(world_hit.first == taken[hit.first] and world_hit.second == taken[hit.second]);
            try expect(hit.impulse == world_hit.impulse and hit.speed == world_hit.speed);
        }
        crashed = crashed or count > 0;
    }
    try expect(crashed);
}

test "a restored world runs the same bits, through a crash" {
    var world: World = .{};
    defer world.deinit();
    try twoCars(&world);
    for (0..30) |step| world.step(&inputs(step), dt);
    var size: u32 = undefined;
    try expect(exports.world_snapshot_size(&world, &size));
    var saved: [root.world.max_snapshot_size]u8 = undefined;
    try expect(exports.world_snapshot(&world, &saved, size));
    var first: [steps]u64 = undefined;
    for (&first, 30..) |*hash, step| {
        world.step(&inputs(step), dt);
        try expect(exports.world_hash(&world, hash));
    }
    try expect(exports.world_restore(&world, &saved, size));
    for (first, 30..) |hash, step| {
        world.step(&inputs(step), dt);
        var again: u64 = undefined;
        try expect(exports.world_hash(&world, &again));
        try expect(again == hash);
    }
}

test "a restore needs the same slots taken and the same size, and changes nothing when refused" {
    var world: World = .{};
    defer world.deinit();
    try twoCars(&world);
    const size = world.snapshotSize();
    var saved: [root.world.max_snapshot_size]u8 = undefined;
    world.snapshot(saved[0..size]);
    world.step(&inputs(0), dt);
    const moved = world.hash();

    try expect(!exports.world_restore(&world, &saved, size - 1)); // cut short
    try expect(!exports.world_restore(&world, &saved, size + 1));
    var other_kind = saved;
    other_kind[0] = 0; // slot 0 open in the snapshot
    try expect(!exports.world_restore(&world, &other_kind, size));
    other_kind[0] = 7; // no such kind
    try expect(!exports.world_restore(&world, &other_kind, size));
    try expect(world.hash() == moved);

    try expect(exports.world_remove(&world, 3)); // a leave after the snapshot
    try expect(!exports.world_restore(&world, &saved, size));
}

test "the C ABI refuses null pointers, slots out of range, taken or open slots and bad steps" {
    var state: sim.State = undefined;
    var number: u32 = undefined;
    var hash: u64 = undefined;
    var bytes: [4]u8 = undefined;
    var hits: [4]root.Hit = undefined;
    const all: [max_slots]sim.Input = @splat(.{});
    try expect(!exports.world_load_track(null, "a", "b"));
    try expect(!exports.world_add_d3_car(null, 0, hatch_path, &poses[0]));
    try expect(!exports.world_remove(null, 0));
    try expect(!exports.world_step(null, &all, max_slots, dt));
    try expect(!exports.world_get_state(null, 0, &state));
    try expect(!exports.world_hits(null, &hits, hits.len, &number));
    try expect(!exports.world_snapshot_size(null, &number));
    try expect(!exports.world_snapshot(null, &bytes, bytes.len));
    try expect(!exports.world_restore(null, &bytes, bytes.len));
    try expect(!exports.world_hash(null, &hash));
    exports.world_destroy(null);

    const world = exports.world_create() orelse return error.OutOfMemory;
    defer exports.world_destroy(world);
    try expect(!exports.world_load_track(world, null, "b"));
    try expect(!exports.world_load_track(world, "no/such/track.jpk", "no/such/materials.zon"));
    try expect(!exports.world_add_d3_car(world, max_slots, hatch_path, &poses[0]));
    try expect(!exports.world_add_d3_car(world, 0, null, &poses[0]));
    try expect(!exports.world_add_d3_car(world, 0, hatch_path, null));
    try expect(!exports.world_add_d3_car(world, 0, "no/such/car.zon", &poses[0]));
    try expect(world.slots[0] == .open);
    try expect(exports.world_add_d3_car(world, 0, hatch_path, &poses[0]));
    try expect(!exports.world_add_d3_car(world, 0, hatch_path, &poses[1])); // taken
    try expect(!exports.world_remove(world, 1)); // open
    try expect(!exports.world_remove(world, max_slots));
    try expect(!exports.world_get_state(world, 1, &state));
    try expect(!exports.world_get_state(world, max_slots, &state));
    try expect(!exports.world_get_state(world, 0, null));
    try expect(exports.world_get_state(world, 0, &state));
    try expect(!exports.world_step(world, &all, max_slots - 1, dt));
    try expect(!exports.world_step(world, null, max_slots, dt));
    try expect(!exports.world_step(world, &all, max_slots, 0));
    try expect(!exports.world_step(world, &all, max_slots, std.math.nan(f32)));
    try expect(exports.world_step(world, &all, max_slots, dt));
    try expect(!exports.world_snapshot(world, &bytes, bytes.len)); // too small for one car
    try expect(!exports.world_hits(world, null, 4, &number));
    try expect(!exports.world_hits(world, &hits, 4, null));
    try expect(exports.world_hits(world, &hits, 4, &number) and number == 0);
}
