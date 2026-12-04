// The world of a match on made-up hatches (sim/data/cars/hatch.zon) and a coupe (coupe.zon, DR1): it runs the same
// physics as one Sim per car and sim_collide_cars, a restored world runs the same bits, and the C ABI refuses what it
// cannot do.
const std = @import("std");
const root = @import("world");
const data = @import("data");

const sim = root.sim;
const exports = root.exports;
const World = root.world.World;
const max_slots = 16; // the tests' worlds
const max_snapshot_size = max_slots * root.world.max_slot_size;
const pack = root.pack;
const mesh = root.mesh;
const dt = sim.d3_dt;
const expect = std.testing.expect;

const hatch_path = "data/cars/hatch.zon";
const coupe_path = "data/cars/coupe.zon";
const materials_path = "data/materials/generic.zon";
const steps = 150;
var files: std.heap.ArenaAllocator = .init(std.heap.page_allocator); // parsed test data, kept until exit

// flat tarmac, a wall across the way ahead, 30 m along -y, facing +y
fn level() !mesh.Mesh {
    const Triangle = mesh.Triangle;
    const ground = [2]Triangle{
        .fromCorners(.{ .{ -50, 50, 0 }, .{ -50, -50, 0 }, .{ 50, 50, 0 } }, 0),
        .fromCorners(.{ .{ 50, 50, 0 }, .{ -50, -50, 0 }, .{ 50, -50, 0 } }, 0),
    };
    return tarmac(&(ground ++ wall_triangles));
}

const wall_triangles = [2]mesh.Triangle{
    .fromCorners(.{ .{ -50, -30, 0 }, .{ -50, -30, 5 }, .{ 50, -30, 0 } }, 0),
    .fromCorners(.{ .{ 50, -30, 0 }, .{ -50, -30, 5 }, .{ 50, -30, 5 } }, 0),
};

fn tarmac(triangles: []const mesh.Triangle) !mesh.Mesh {
    const materials = try root.zon.parse([]root.material.Material, std.testing.allocator, files.allocator(), data.materials);
    return mesh.Mesh.init(sim.allocator, triangles, materials[root.material.find(materials, "TSD*".*).?..][0..1]);
}

fn tarmacLevel() !root.level.Level {
    var next: root.level.Level = .{};
    try next.setTrack(try level());
    return next;
}

// two hatches head on: slot 0 from the origin along -y, slot 3 from y = -14 back toward it, 0.6 m apart across
const poses = [2]sim.State{
    .{ .position = .{ 0, 0, 0.39 }, .axes = .{ .{ 1, 0, 0 }, .{ 0, 1, 0 }, .{ 0, 0, 1 } }, .velocity = @splat(0), .angular_velocity = @splat(0) },
    .{ .position = .{ 0.6, -14, 0.39 }, .axes = .{ .{ -1, 0, 0 }, .{ 0, -1, 0 }, .{ 0, 0, 1 } }, .velocity = @splat(0), .angular_velocity = @splat(0) },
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

fn stateBytes(world: *const World, slot: usize) [sim.d3_snapshot_size]u8 {
    var bytes: [sim.d3_snapshot_size]u8 = undefined;
    var cursor: [*]u8 = &bytes;
    pack.move(&world.slots[slot].d3.state, &cursor, .save);
    return bytes;
}

// a car's step in the world is its Sim's step until it meets another body; then the world solves the pair
test "the world runs the same bits as one Sim per car until they crash, and reports the crash" {
    var world = try World.init(max_slots);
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
        crashed = crashed or world.hit_count > 0;
        if (crashed) continue;
        for (&sims, taken, 0..) |*one, slot, car| {
            try expect(sim.sim_step(one, &input(step, car), dt));
            var expected: [sim.d3_snapshot_size]u8 = undefined;
            try expect(sim.sim_snapshot(one, &expected, (&expected).len));
            try expect(std.mem.eql(u8, &expected, &stateBytes(&world, slot)));
        }
    }
    try expect(crashed);
    try expect(world.hits[0].first == taken[0] and world.hits[0].second == taken[1]);
}

test "with car on car off, crashing cars pass through each other: each runs its Sim's bits throughout" {
    var world = try World.init(max_slots);
    defer world.deinit();
    try twoCars(&world);
    try expect(exports.world_set_kinds_meet(&world, @intFromEnum(root.contact.Kind.car), @intFromEnum(root.contact.Kind.car), false));
    var sims: [2]sim.Sim = .{ .{}, .{} };
    defer for (&sims) |*one| one.level.deinit();
    for (&sims, poses) |*one, pose| {
        try one.level.setTrack(try level());
        one.game.d3.body = sim.fromAbi(pose);
        root.force.rest(one.car, &one.game.d3);
    }
    var passed = false;
    for (0..steps) |step| {
        const all = inputs(step);
        world.step(&all, dt);
        try expect(world.hit_count == 0);
        for (&sims, taken, 0..) |*one, slot, car| {
            try expect(sim.sim_step(one, &input(step, car), dt));
            var expected: [sim.d3_snapshot_size]u8 = undefined;
            try expect(sim.sim_snapshot(one, &expected, (&expected).len));
            try expect(std.mem.eql(u8, &expected, &stateBytes(&world, slot)));
        }
        passed = passed or world.slots[taken[0]].d3.state.body.position[1] < world.slots[taken[1]].d3.state.body.position[1];
    }
    try expect(passed);
}

test "the C ABI refuses a kind out of range and a null world" {
    var world = try World.init(max_slots);
    defer world.deinit();
    try expect(!exports.world_set_kinds_meet(null, 0, 0, false));
    try expect(!exports.world_set_kinds_meet(&world, 3, 0, false));
    try expect(!exports.world_set_kinds_meet(&world, 0, 3, false));
    try expect(world.meets.table[0][0]);
}

test "a world of 64 slots, as RBR's: 64 bodies dropped in a row all rest on the track, and a restore runs the same" {
    const world = exports.world_create(64) orelse return error.OutOfMemory;
    defer exports.world_destroy(world);
    var count: u32 = undefined;
    try expect(exports.world_slots(world, &count) and count == 64);
    try world.level.setTrack(try level());
    for (0..64) |slot| try expect(exports.world_add_body(world, @intCast(slot), &box, &boxAt(@as(f32, @floatFromInt(slot % 8)) * 2 - 7, @as(f32, @floatFromInt(slot / 8)) * 2 - 7, 1)));
    const none: [64]sim.Input = @splat(.{});
    for (0..60) |_| try expect(exports.world_step(world, &none, none.len, dt));
    var size: u32 = undefined;
    try expect(exports.world_snapshot_size(world, &size));
    var saved: [64 * root.world.max_slot_size]u8 = undefined;
    try expect(exports.world_snapshot(world, &saved, size));
    var first: u64 = undefined;
    for (0..20) |_| try expect(exports.world_step(world, &none, none.len, dt));
    try expect(exports.world_hash(world, &first));
    try expect(exports.world_restore(world, &saved, size));
    for (0..20) |_| try expect(exports.world_step(world, &none, none.len, dt));
    var again: u64 = undefined;
    try expect(exports.world_hash(world, &again) and again == first);
    for (0..64) |slot| {
        var state: sim.State = undefined;
        try expect(exports.world_get_state(world, @intCast(slot), &state));
        try expectRestsAt(state, box_rest);
    }
}

test "world_create refuses no slots and more than the most, and world_slots a null world" {
    try expect(exports.world_create(0) == null);
    try expect(exports.world_create(root.world.max_slot_count + 1) == null);
    var count: u32 = undefined;
    try expect(!exports.world_slots(null, &count));
    const world = exports.world_create(1) orelse return error.OutOfMemory;
    defer exports.world_destroy(world);
    try expect(!exports.world_slots(world, null));
}

// a snapshot after 30 steps, the hashes of a run from there, then the same hashes again from the snapshot
fn expectRestoredRunsSame(world: *World, inputs_of: *const fn (usize) [max_slots]sim.Input, step_dt: f32) !void {
    for (0..30) |step| world.step(&inputs_of(step), step_dt);
    var size: u32 = undefined;
    try expect(exports.world_snapshot_size(world, &size));
    var saved: [max_snapshot_size]u8 = undefined;
    try expect(exports.world_snapshot(world, &saved, size));
    var first: [steps]u64 = undefined;
    for (&first, 30..) |*hash, step| {
        world.step(&inputs_of(step), step_dt);
        try expect(exports.world_hash(world, hash));
    }
    try expect(exports.world_restore(world, &saved, size));
    for (first, 30..) |hash, step| {
        world.step(&inputs_of(step), step_dt);
        var again: u64 = undefined;
        try expect(exports.world_hash(world, &again));
        try expect(again == hash);
    }
}

test "a restored world runs the same bits, through a crash" {
    var world = try World.init(max_slots);
    defer world.deinit();
    try twoCars(&world);
    try expectRestoredRunsSame(&world, inputs, dt);
}

// a hatch in slot 1 from z = 0 north, a DR1 coupe in slot 5 from z = 12 south, on the same line
const mixed_poses = [2]sim.State{
    .{ .position = .{ 0, 0, 0.39 }, .axes = .{ .{ 1, 0, 0 }, .{ 0, 1, 0 }, .{ 0, 0, 1 } }, .velocity = @splat(0), .angular_velocity = @splat(0) },
    .{ .position = .{ 0, -12, 0.45 }, .axes = .{ .{ -1, 0, 0 }, .{ 0, -1, 0 }, .{ 0, 0, 1 } }, .velocity = @splat(0), .angular_velocity = @splat(0) },
};
const hatch_slot = 1;
const coupe_slot = 5;
const drive: sim.Input = .{ .throttle = 1, .gear = 1 };

fn mixedInputs(_: usize) [max_slots]sim.Input {
    var all: [max_slots]sim.Input = @splat(.{});
    all[hatch_slot] = drive;
    all[coupe_slot] = drive;
    return all;
}

fn mixedCars(world: *World) !void {
    try world.setLevel(try tarmacLevel());
    try expect(exports.world_add_d3_car(world, hatch_slot, hatch_path, &mixed_poses[0]));
    try expect(exports.world_add_dr1_car(world, coupe_slot, coupe_path, materials_path, &mixed_poses[1]));
}

fn dr1Bytes(world: *const World, slot: usize) [sim.dr1_snapshot_size]u8 {
    var bytes: [sim.dr1_snapshot_size]u8 = undefined;
    var cursor: [*]u8 = &bytes;
    pack.move(&world.slots[slot].dr1.game.state, &cursor, .save);
    return bytes;
}

fn distance(first: [3]f32, second: [3]f32) f32 {
    const offset: @Vector(3, f32) = @as(@Vector(3, f32), first) - @as(@Vector(3, f32), second);
    return @sqrt(@reduce(.Add, offset * offset));
}

test "a DR1 car in the world runs the same bits as in its own Sim, and stays out of the car pairs" {
    var world = try World.init(max_slots);
    defer world.deinit();
    try mixedCars(&world);
    var hatch: sim.Sim = .{};
    defer hatch.level.deinit();
    try hatch.level.setTrack(try level());
    hatch.game.d3.body = sim.fromAbi(mixed_poses[0]);
    root.force.rest(hatch.car, &hatch.game.d3);
    var coupe: sim.Sim = .{};
    defer {
        sim.allocator.free(coupe.game.dr1.track_materials);
        if (coupe.files) |*car_files| car_files.deinit();
        coupe.level.deinit();
    }
    try coupe.level.setTrack(try level());
    try expect(sim.sim_load_dr1_car_on_level(&coupe, coupe_path, materials_path, &mixed_poses[1]));

    var closest: f32 = std.math.inf(f32);
    for (0..240) |step| {
        world.step(&mixedInputs(step), sim.dr1_dt);
        try expect(sim.sim_step(&hatch, &drive, sim.dr1_dt));
        try expect(sim.sim_step(&coupe, &drive, sim.dr1_dt));
        var expected_hatch: [sim.d3_snapshot_size]u8 = undefined;
        try expect(sim.sim_snapshot(&hatch, &expected_hatch, (&expected_hatch).len));
        try expect(std.mem.eql(u8, &expected_hatch, &stateBytes(&world, hatch_slot)));
        var expected_coupe: [sim.dr1_snapshot_size]u8 = undefined;
        try expect(sim.sim_snapshot(&coupe, &expected_coupe, (&expected_coupe).len));
        try expect(std.mem.eql(u8, &expected_coupe, &dr1Bytes(&world, coupe_slot)));
        try expect(world.hit_count == 0);
        var hatch_state: sim.State = undefined;
        var coupe_state: sim.State = undefined;
        try expect(exports.world_get_state(&world, hatch_slot, &hatch_state));
        try expect(exports.world_get_state(&world, coupe_slot, &coupe_state));
        closest = @min(closest, distance(hatch_state.position, coupe_state.position));
    }
    try expect(closest < 1); // they drove through each other
}

test "a restored world with a DR1 car runs the same bits" {
    var world = try World.init(max_slots);
    defer world.deinit();
    try mixedCars(&world);
    try expectRestoredRunsSame(&world, mixedInputs, sim.dr1_dt);
}

test "a DR1 car added before the level fits to it, sea level and materials, when the level comes" {
    var world = try World.init(max_slots);
    defer world.deinit();
    try expect(exports.world_add_dr1_car(&world, 0, coupe_path, materials_path, &mixed_poses[1]));
    const before = world.hash();
    for (0..10) |step| world.step(&mixedInputs(step), sim.dr1_dt);
    try expect(world.hash() == before); // DR1 needs a mesh
    var next = try tarmacLevel();
    next.sea_level = 120;
    try world.setLevel(next);
    try expect(exports.world_add_dr1_car(&world, 1, coupe_path, materials_path, &mixed_poses[1]));
    var all: [max_slots]sim.Input = @splat(.{});
    all[0] = drive;
    all[1] = drive;
    for (0..120) |_| {
        world.step(&all, sim.dr1_dt);
        try expect(std.mem.eql(u8, &dr1Bytes(&world, 0), &dr1Bytes(&world, 1)));
    }
}

test "a restore needs the same slots taken and the same size, and changes nothing when refused" {
    var world = try World.init(max_slots);
    defer world.deinit();
    try twoCars(&world);
    const size = world.snapshotSize();
    var saved: [max_snapshot_size]u8 = undefined;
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
    try expect(!exports.world_add_dr1_car(null, 0, coupe_path, materials_path, &poses[0]));
    try expect(!exports.world_remove(null, 0));
    try expect(!exports.world_step(null, &all, max_slots, dt));
    try expect(!exports.world_get_state(null, 0, &state));
    try expect(!exports.world_hits(null, &hits, hits.len, &number));
    try expect(!exports.world_snapshot_size(null, &number));
    try expect(!exports.world_snapshot(null, &bytes, bytes.len));
    try expect(!exports.world_restore(null, &bytes, bytes.len));
    try expect(!exports.world_hash(null, &hash));
    exports.world_destroy(null);

    const world = exports.world_create(max_slots) orelse return error.OutOfMemory;
    defer exports.world_destroy(world);
    try expect(!exports.world_load_track(world, null, "b"));
    try expect(!exports.world_load_track(world, "no/such/track.jpk", "no/such/materials.zon"));
    try expect(!exports.world_add_d3_car(world, max_slots, hatch_path, &poses[0]));
    try expect(!exports.world_add_d3_car(world, 0, null, &poses[0]));
    try expect(!exports.world_add_d3_car(world, 0, hatch_path, null));
    try expect(!exports.world_add_d3_car(world, 0, "no/such/car.zon", &poses[0]));
    try expect(world.slots[0] == .open);
    try expect(!exports.world_add_dr1_car(world, max_slots, coupe_path, materials_path, &poses[0]));
    try expect(!exports.world_add_dr1_car(world, 0, null, materials_path, &poses[0]));
    try expect(!exports.world_add_dr1_car(world, 0, coupe_path, null, &poses[0]));
    try expect(!exports.world_add_dr1_car(world, 0, coupe_path, materials_path, null));
    try expect(!exports.world_add_dr1_car(world, 0, "no/such/car.zon", materials_path, &poses[0]));
    try expect(!exports.world_add_dr1_car(world, 0, coupe_path, "no/such/materials.zon", &poses[0]));
    try expect(world.slots[0] == .open);
    try expect(exports.world_add_d3_car(world, 0, hatch_path, &poses[0]));
    try expect(!exports.world_add_dr1_car(world, 0, coupe_path, materials_path, &poses[1])); // taken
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
    var level_hits: [4]root.world.LevelHit = undefined;
    try expect(!exports.world_level_hits(null, &level_hits, level_hits.len, &number));
    try expect(!exports.world_level_hits(world, null, 4, &number));
    try expect(!exports.world_level_hits(world, &level_hits, 4, null));
    try expect(exports.world_level_hits(world, &level_hits, 4, &number) and number == 0);
}

// free bodies: a made-up box the size of a hay bale, 0.5 x 0.4 x 0.9 m with its margin
const box_corners = [8][3]f32{
    .{ -0.22, 0.42, -0.17 }, .{ -0.22, -0.42, -0.17 }, .{ -0.22, 0.42, 0.17 }, .{ -0.22, -0.42, 0.17 },
    .{ 0.22, 0.42, -0.17 },  .{ 0.22, -0.42, -0.17 },  .{ 0.22, 0.42, 0.17 },  .{ 0.22, -0.42, 0.17 },
};
const box_pieces = [1]exports.Piece{.{ .corners = &box_corners, .corner_count = box_corners.len }};
const box: exports.FreeBody = .{ .mass = 25, .inertia = .{ 2.0, 0.85, 2.2 }, .margin = 0.03, .friction = 0.6, .softness = 1000, .pieces = &box_pieces, .piece_count = 1 };
const box_rest = 0.22; // m, its centre on the track: half its core, its margin, the track's

fn boxAt(x: f32, y: f32, z: f32) sim.State {
    return .{ .position = .{ x, y, z }, .axes = .{ .{ 1, 0, 0 }, .{ 0, 1, 0 }, .{ 0, 0, 1 } }, .velocity = @splat(0), .angular_velocity = @splat(0) };
}

fn expectRestsAt(state: sim.State, height: f32) !void {
    try expect(@abs(state.position[2] - height) < 0.03);
    try expect(@sqrt(@reduce(.Add, @as(@Vector(3, f32), state.velocity) * @as(@Vector(3, f32), state.velocity))) < 0.05);
    try expect(state.axes[2][2] > 0.99);
}

test "a free body dropped on the track comes to rest on it, and a loose one slid into another pushes it" {
    var world = try World.init(max_slots);
    defer world.deinit();
    try world.level.setTrack(try level());
    try expect(exports.world_add_body(&world, 2, &box, &boxAt(0, 0, 1)));
    try expect(exports.world_add_loose_body(&world, 0, &box, &boxAt(3, 0, 1)));
    try expect(exports.world_add_loose_body(&world, 1, &box, &boxAt(-6, 0, box_rest)));
    var sliding = boxAt(-7.5, 0, box_rest);
    sliding.velocity[0] = 6;
    try expect(exports.world_add_loose_body(&world, 2, &box, &sliding));
    const none: [max_slots]sim.Input = @splat(.{});
    for (0..100) |_| {
        try expect(exports.world_step(&world, &none, max_slots, dt));
        try expect(exports.world_step_loose(&world, dt));
    }
    var state: sim.State = undefined;
    try expect(exports.world_get_state(&world, 2, &state));
    try expectRestsAt(state, box_rest);
    try expect(exports.world_get_loose_state(&world, 0, &state));
    try expectRestsAt(state, box_rest);
    try expect(exports.world_get_loose_state(&world, 1, &state));
    try expect(state.position[0] > -5.9); // pushed
    var slid: sim.State = undefined;
    try expect(exports.world_get_loose_state(&world, 2, &slid));
    try expect(slid.position[0] < state.position[0] - 0.4); // not through it
}

test "a body dropped on the track: a level hit names its slot, under it, pushing up" {
    var world = try World.init(max_slots);
    defer world.deinit();
    try world.level.setTrack(try level());
    try expect(exports.world_add_body(&world, 2, &box, &boxAt(1, -3, 1)));
    const none: [max_slots]sim.Input = @splat(.{});
    var landed = false;
    for (0..40) |_| {
        try expect(exports.world_step(&world, &none, max_slots, dt));
        var hits: [max_slots]root.world.LevelHit = undefined;
        var count: u32 = undefined;
        try expect(exports.world_level_hits(&world, &hits, hits.len, &count));
        for (hits[0..count]) |hit| {
            landed = true;
            try expect(hit.slot == 2 and hit.impulse > 0);
            try expect(hit.normal[2] > 0.99);
            try expect(@abs(hit.point[0] - 1) < 0.3 and @abs(hit.point[1] + 3) < 0.3 and @abs(hit.point[2]) < 0.05);
        }
    }
    try expect(landed);
}

test "a free body dropped on another rests on it: solid on solid, loose on solid, loose on loose" {
    var world = try World.init(max_slots);
    defer world.deinit();
    try world.level.setTrack(try level());
    const stacked = box_rest + 0.4; // two halves of a core, two margins
    try expect(exports.world_add_body(&world, 0, &box, &boxAt(0, 0, box_rest)));
    try expect(exports.world_add_body(&world, 1, &box, &boxAt(0, 0, stacked + 0.3)));
    try expect(exports.world_add_body(&world, 2, &box, &boxAt(3, 0, box_rest)));
    try expect(exports.world_add_loose_body(&world, 0, &box, &boxAt(3, 0, stacked + 0.3)));
    try expect(exports.world_add_loose_body(&world, 1, &box, &boxAt(-3, 0, box_rest)));
    try expect(exports.world_add_loose_body(&world, 2, &box, &boxAt(-3, 0, stacked + 0.3)));
    const none: [max_slots]sim.Input = @splat(.{});
    for (0..150) |_| {
        try expect(exports.world_step(&world, &none, max_slots, dt));
        try expect(exports.world_step_loose(&world, dt));
    }
    var state: sim.State = undefined;
    for ([2]u32{ 0, 2 }) |slot| {
        try expect(exports.world_get_state(&world, slot, &state));
        try expectRestsAt(state, box_rest);
    }
    try expect(exports.world_get_state(&world, 1, &state));
    try expectRestsAt(state, stacked);
    try expect(exports.world_get_loose_state(&world, 1, &state));
    try expectRestsAt(state, box_rest);
    for ([2]u32{ 0, 2 }) |index| {
        try expect(exports.world_get_loose_state(&world, index, &state));
        try expectRestsAt(state, stacked);
    }
}

fn straight(_: usize) [max_slots]sim.Input {
    var all: [max_slots]sim.Input = @splat(.{});
    all[0] = .{ .throttle = 1, .gear = 1 };
    return all;
}

// a hatch in slot 0 drives ahead (-y) into a box 6 m on; the other world has no box
fn intoBox(with_box: *World, without: *World, add: *const fn (*World) bool) !void {
    for ([2]*World{ with_box, without }) |world| {
        try world.level.setTrack(try level());
        try expect(exports.world_add_d3_car(world, 0, hatch_path, &poses[0]));
    }
    try expect(add(with_box));
}

fn looseBox(world: *World) bool {
    return exports.world_add_loose_body(world, 0, &box, &boxAt(0, -6, box_rest));
}

fn solidBox(world: *World) bool {
    return exports.world_add_body(world, 1, &box, &boxAt(0, -6, box_rest));
}

test "a loose body never changes a car's bits, and the car pushes it" {
    var with_box = try World.init(max_slots);
    defer with_box.deinit();
    var without = try World.init(max_slots);
    defer without.deinit();
    try intoBox(&with_box, &without, looseBox);
    for (0..100) |step| {
        for ([2]*World{ &with_box, &without }) |world| {
            world.step(&straight(step), dt);
            world.stepLoose(dt);
        }
        try expect(std.mem.eql(u8, &stateBytes(&with_box, 0), &stateBytes(&without, 0)));
    }
    var state: sim.State = undefined;
    try expect(exports.world_get_loose_state(&with_box, 0, &state));
    try expect(state.position[1] < -7);
}

test "a solid body pushes back on the car, and the hit names its slot" {
    var with_box = try World.init(max_slots);
    defer with_box.deinit();
    var without = try World.init(max_slots);
    defer without.deinit();
    try intoBox(&with_box, &without, solidBox);
    var hit = false;
    for (0..100) |step| {
        for ([2]*World{ &with_box, &without }) |world| world.step(&straight(step), dt);
        for (with_box.hits[0..with_box.hit_count]) |each| {
            if (each.first != 0 or each.second != 1 or hit) continue;
            hit = true; // the first: the car, driving along -y, pushed back at a point ahead of it
            try expect(each.normal[1] > 0.9);
            try expect(each.point[1] < with_box.slots[0].d3.state.body.position[1]);
        }
    }
    try expect(hit);
    try expect(!std.mem.eql(u8, &stateBytes(&with_box, 0), &stateBytes(&without, 0)));
    var state: sim.State = undefined;
    try expect(exports.world_get_state(&with_box, 1, &state));
    try expect(state.position[1] < -7);
}

test "a restored world runs the same bits with a solid body; a loose one stays out of the snapshot" {
    var world = try World.init(max_slots);
    defer world.deinit();
    var unused = try World.init(max_slots);
    defer unused.deinit();
    try intoBox(&world, &unused, solidBox);
    try expectRestoredRunsSame(&world, straight, dt);

    const size = world.snapshotSize();
    try expect(looseBox(&world));
    try expect(world.snapshotSize() == size);
    var saved: [max_snapshot_size]u8 = undefined;
    world.snapshot(saved[0..size]);
    const hash = world.hash();
    for (0..10) |_| world.stepLoose(dt);
    try expect(world.hash() == hash);
    var before: sim.State = undefined;
    try expect(exports.world_get_loose_state(&world, 0, &before));
    try expect(exports.world_restore(&world, &saved, size));
    var after: sim.State = undefined;
    try expect(exports.world_get_loose_state(&world, 0, &after));
    try expect(std.meta.eql(before, after));
}

test "the C ABI refuses a free body it cannot step, and places it can't take" {
    const world = exports.world_create(max_slots) orelse return error.OutOfMemory;
    defer exports.world_destroy(world);
    var state: sim.State = undefined;
    const pose = boxAt(0, 0, 1);
    try expect(!exports.world_add_body(null, 0, &box, &pose));
    try expect(!exports.world_add_body(world, 0, null, &pose));
    try expect(!exports.world_add_body(world, 0, &box, null));
    try expect(!exports.world_add_body(world, max_slots, &box, &pose));
    try expect(!exports.world_add_loose_body(null, 0, &box, &pose));
    try expect(!exports.world_add_loose_body(world, exports.world_loose_places(), &box, &pose));
    try expect(!exports.world_remove_loose_body(null, 0));
    try expect(!exports.world_remove_loose_body(world, 0)); // open
    try expect(!exports.world_get_loose_state(world, 0, &state)); // open
    try expect(!exports.world_step_loose(null, dt));
    try expect(!exports.world_step_loose(world, 0));
    try expect(!exports.world_step_loose(world, std.math.inf(f32)));

    var bad_pose = pose;
    bad_pose.position[0] = std.math.nan(f32);
    try expect(!exports.world_add_body(world, 0, &box, &bad_pose));
    const nan = std.math.nan(f32);
    const empty_piece = [1]exports.Piece{.{ .corners = &box_corners, .corner_count = 0 }};
    const null_piece = [1]exports.Piece{.{ .corners = null, .corner_count = 8 }};
    const nan_corners = [1][3]f32{.{ nan, 0, 0 }};
    const nan_piece = [1]exports.Piece{.{ .corners = &nan_corners, .corner_count = 1 }};
    const many_corners: [root.contact.max_corners + 1][3]f32 = @splat(.{ 0, 0, 0 });
    const many_piece = [1]exports.Piece{.{ .corners = &many_corners, .corner_count = many_corners.len }};
    var bad = [_]exports.FreeBody{ box, box, box, box, box, box, box, box, box, box };
    bad[0].pieces = null;
    bad[1].piece_count = 0;
    bad[2].pieces = &empty_piece;
    bad[3].pieces = &null_piece;
    bad[4].pieces = &nan_piece;
    bad[5].pieces = &many_piece;
    bad[6].mass = 0;
    bad[7].inertia[1] = -1;
    bad[8].softness = 0;
    bad[9].margin = std.math.inf(f32);
    for (&bad) |*body| {
        try expect(!exports.world_add_body(world, 0, body, &pose));
        try expect(!exports.world_add_loose_body(world, 0, body, &pose));
    }
    try expect(world.slots[0] == .open and world.loose[0] == null);

    try expect(exports.world_add_body(world, 0, &box, &pose));
    try expect(!exports.world_add_body(world, 0, &box, &pose)); // taken
    try expect(!exports.world_add_d3_car(world, 0, hatch_path, &poses[0])); // taken
    try expect(exports.world_add_loose_body(world, 0, &box, &pose));
    try expect(!exports.world_add_loose_body(world, 0, &box, &pose)); // taken
    var all: [max_slots]sim.Input = @splat(.{});
    all[0].throttle = nan; // a body's input is not read
    try expect(exports.world_step(world, &all, max_slots, dt));
    try expect(exports.world_get_state(world, 0, &state));
    try expect(exports.world_remove(world, 0));
    try expect(exports.world_remove_loose_body(world, 0));
    try expect(world.slots[0] == .open and world.loose[0] == null);
}

// the hatch with no vehicle and no gravity, turned 10 degrees, flown at 12 m/s along -y into what stands at y = -30:
// each step it moves, then its contacts are solved
const Into = enum { wall, fixed_box, heavy_box };

fn flyInto(into: Into) !root.body.State {
    var one: sim.Sim = .{};
    const turn = std.math.degreesToRadians(10.0);
    var car_state: root.body.State = .{ .position = .{ 0.3, -24, 2 }, .axes = .{ .{ @cos(turn), @sin(turn), 0 }, .{ -@sin(turn), @cos(turn), 0 }, .{ 0, 0, 1 } }, .velocity = .{ 0, -12, 0 }, .angular_velocity = @splat(0) };
    var wall = try tarmac(&wall_triangles);
    defer wall.deinit();
    var level_pose = root.contact.still;
    const slab = [8]@Vector(3, f32){ .{ -50, -0.5, -2.5 }, .{ 50, -0.5, -2.5 }, .{ -50, 0.5, -2.5 }, .{ 50, 0.5, -2.5 }, .{ -50, -0.5, 2.5 }, .{ 50, -0.5, 2.5 }, .{ -50, 0.5, 2.5 }, .{ 50, 0.5, 2.5 } };
    const pieces = [1][]const @Vector(3, f32){&slab};
    var box_state = root.contact.still;
    box_state.position = .{ 0, -30.5, 2.5 }; // its face at y = -30, as the wall's
    const box_hull = blk: {
        var hull = root.contact.level_hull;
        hull.pieces = &pieces;
        break :blk hull;
    };
    const car: root.contact.Body = .of(one.car.rigid(), one.car.hull.?, &car_state, .car);
    const heavy: root.contact.Body = .of(.{ .mass = 1e9, .inertia = .{ 1e12, 1e12, 1e12 } }, box_hull, &box_state, .free);
    const bodies = [2]root.contact.Body{ car, switch (into) {
        .wall => root.contact.levelBody(&level_pose),
        .fixed_box => heavy.fixed(),
        .heavy_box => heavy,
    } };
    for (0..60) |_| {
        car_state = root.body.advance(car_state, dt);
        box_state = root.body.advance(box_state, dt);
        var found: [root.contact.max_contacts]root.contact.Pair = undefined;
        const pairs = switch (into) {
            .wall => root.contact.collideLevel(&bodies, 1, .{}, &wall, &found, dt),
            .fixed_box, .heavy_box => root.contact.collide(&bodies, .{}, &found, dt),
        };
        var hits: [1]root.Hit = undefined;
        var fixed: root.solver.FixedScratch(root.contact.max_contacts, bodies.len) = .{};
        _ = root.solver.solve(&bodies, pairs, dt, fixed.scratch(), &hits);
    }
    return car_state;
}

// a static is a body that nothing moves: the same contacts and rows, whatever it is made of
test "a car hits a wall, a box of the same face that nothing moves and a very heavy one alike" {
    const wall = try flyInto(.wall);
    const fixed_box = try flyInto(.fixed_box);
    const heavy_box = try flyInto(.heavy_box);
    try expect(wall.velocity[1] > 0); // it hit and came off
    try expectNear(wall, fixed_box, 0.005); // two triangles against one box: the same face, other pieces
    try expectNear(fixed_box, heavy_box, 1e-4);
}

// positions m, velocities m/s and spins rad/s within tolerance
fn expectNear(first: root.body.State, second: root.body.State, tolerance: f32) !void {
    for ([_][2]@Vector(3, f32){ .{ first.position, second.position }, .{ first.velocity, second.velocity }, .{ first.angular_velocity, second.angular_velocity } }) |both| {
        try expect(@reduce(.Max, @abs(both[0] - both[1])) < tolerance);
    }
}
