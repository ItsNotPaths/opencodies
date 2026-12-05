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
    return tarmac(&(ground_triangles ++ wall_triangles));
}

const ground_triangles = [2]mesh.Triangle{
    .fromCorners(.{ .{ -50, 50, 0 }, .{ -50, -50, 0 }, .{ 50, 50, 0 } }, 0),
    .fromCorners(.{ .{ 50, 50, 0 }, .{ -50, -50, 0 }, .{ 50, -50, 0 } }, 0),
};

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
    try expect(!exports.world_set_kinds_meet(&world, 4, 0, false));
    try expect(!exports.world_set_kinds_meet(&world, 0, 4, false));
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
    var bad = [_]exports.FreeBody{ box, box, box, box, box, box, box, box, box, box, box, box };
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
    bad[10].crush_speed = 0;
    bad[11].crush_speed = nan;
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

// the hatch with no vehicle and no gravity, turned and flown into what stands at y = -30: each step it moves, then its
// contacts are solved
const Into = union(enum) {
    wall,
    fixed_box, // the slab, moved by no push
    box: f32, // the slab of this mass, kg, solid: its inertia scales with it
};

const Flight = struct { car: root.body.State, box: root.body.State, car_mass: f32 };

// along: it travels where it faces, else along -y. crush_speed: the hatch hull's
const Start = struct { turn_degrees: f32 = 10, speed: f32 = 12, along: bool = false, crush_speed: f32 = root.chassis.default_crush_speed, steps: usize = 60 };

fn flyInto(into: Into, start: Start) !Flight {
    var one: sim.Sim = .{};
    const turn = std.math.degreesToRadians(start.turn_degrees);
    const forward = @Vector(3, f32){ @sin(turn), -@cos(turn), 0 };
    const travel = if (start.along) forward else @Vector(3, f32){ 0, -1, 0 };
    var car_state: root.body.State = .{ .position = .{ 0.3, -24, 2 }, .axes = .{ .{ @cos(turn), @sin(turn), 0 }, .{ -@sin(turn), @cos(turn), 0 }, .{ 0, 0, 1 } }, .velocity = travel * @as(@Vector(3, f32), @splat(start.speed)), .angular_velocity = @splat(0) };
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
    var car_hull = one.car.hull.?;
    car_hull.crush_speed = start.crush_speed;
    const car: root.contact.Body = .of(one.car.rigid(), car_hull, &car_state, .car);
    const bodies = [2]root.contact.Body{ car, switch (into) {
        .wall => root.contact.levelBody(&level_pose),
        .fixed_box => slabOf(1, box_hull, &box_state).fixed(),
        .box => |mass| slabOf(mass, box_hull, &box_state),
    } };
    for (0..start.steps) |_| {
        car_state = root.body.advance(car_state, dt);
        box_state = root.body.advance(box_state, dt);
        var found: [root.contact.max_contacts]root.contact.Pair = undefined;
        const pairs = switch (into) {
            .wall => root.contact.collideLevel(&bodies, 1, .{}, &wall, &.{root.contact.track_surface}, &found, dt),
            .fixed_box, .box => root.contact.collide(&bodies, .{}, &found, dt),
        };
        var hits: [1]root.Hit = undefined;
        var fixed: root.solver.FixedScratch(root.contact.max_contacts, bodies.len) = .{};
        _ = root.solver.solve(&bodies, pairs, dt, fixed.scratch(), &hits);
    }
    return .{ .car = car_state, .box = box_state, .car_mass = one.car.rigid().mass };
}

// the 100 x 1 x 5 m slab as a solid of the mass
fn slabOf(mass: f32, hull: root.chassis.Hull, state: *root.body.State) root.contact.Body {
    const inertia = @Vector(3, f32){ 1 + 25, 100 * 100 + 25, 100 * 100 + 1 } * @as(@Vector(3, f32), @splat(mass / 12));
    return .of(.{ .mass = mass, .inertia = inertia }, hull, state, .free);
}

// a static is a body that nothing moves: the same contacts and rows, whatever it is made of
test "a car hits a wall, a box of the same face that nothing moves and a very heavy one alike" {
    const wall = (try flyInto(.wall, .{})).car;
    const fixed_box = (try flyInto(.fixed_box, .{})).car;
    const heavy_box = (try flyInto(.{ .box = 1e9 }, .{})).car;
    try expect(wall.velocity[1] > 0); // it hit and came off
    try expectNear(wall, fixed_box, 0.005); // two triangles against one box: the same face, other pieces
    try expectNear(fixed_box, heavy_box, 1e-4);
}

// one shape, one car, the slab from 1 kg to 1e8 kg: nothing outside pushes, so the two keep the car's momentum; the
// heavier the slab, the more the car comes back off it, until it comes off as off the wall
test "a car into the same slab at rising masses keeps its momentum and comes off it more, to the wall's" {
    const wall = (try flyInto(.wall, .{})).car;
    var last_rebound = -std.math.inf(f32);
    var last_gap = std.math.inf(f32);
    var lightest_speed: f32 = undefined;
    for ([_]f32{ 1, 10, 100, 1e3, 1e4, 1e5, 1e6, 1e7, 1e8 }, 0..) |mass, index| {
        const flight = try flyInto(.{ .box = mass }, .{});
        const brought = flight.car_mass * 12;
        const momentum = flight.car.velocity * @as(@Vector(3, f32), @splat(flight.car_mass)) + flight.box.velocity * @as(@Vector(3, f32), @splat(mass));
        try expect(@reduce(.Max, @abs(momentum - @Vector(3, f32){ 0, -brought, 0 })) < 1e-4 * brought);
        const rebound = flight.car.velocity[1]; // along +y: back off the slab
        try expect(rebound >= last_rebound);
        last_rebound = rebound;
        const gap = @reduce(.Max, @abs(flight.car.velocity - wall.velocity));
        try expect(gap <= last_gap);
        last_gap = gap;
        if (index == 0) lightest_speed = -rebound;
    }
    try expect(lightest_speed > 11.9); // a 1 kg slab barely slows it
    try expect(last_gap < 0.01); // 1e8 kg: as the wall
}

// the hatch on the ground, settled, then coasting at 12 m/s along -y into the level's wall at y = -30, or into a slab
// of the wall's shape, face and material standing on the ground there, of a mass. 3 s
const Drive = struct { car: root.body.State, nearest: f32, box_moved: f32 }; // nearest: the car's least y, m

fn driveInto(into: Into) !Drive {
    var world = try World.init(max_slots);
    defer world.deinit();
    try world.level.setTrack(try switch (into) {
        .wall => level(),
        .fixed_box, .box => tarmac(&ground_triangles),
    });
    try expect(exports.world_add_d3_car(&world, 0, hatch_path, &poses[0]));
    const slab_corners = [8][3]f32{ .{ -50, -0.5, -2.5 }, .{ 50, -0.5, -2.5 }, .{ -50, 0.5, -2.5 }, .{ 50, 0.5, -2.5 }, .{ -50, -0.5, 2.5 }, .{ 50, -0.5, 2.5 }, .{ -50, 0.5, 2.5 }, .{ 50, 0.5, 2.5 } };
    const slab_pieces = [1]exports.Piece{.{ .corners = &slab_corners, .corner_count = slab_corners.len }};
    const slab_at = boxAt(0, -30.5, 2.5 + 2 * root.contact.level_hull.margin);
    switch (into) {
        .wall => {},
        .fixed_box => unreachable,
        .box => |mass| {
            const inertia = @Vector(3, f32){ 1 + 25, 100 * 100 + 25, 100 * 100 + 1 } * @as(@Vector(3, f32), @splat(mass / 12));
            const slab: exports.FreeBody = .{ .mass = mass, .inertia = inertia, .margin = root.contact.level_hull.margin, .friction = root.contact.level_hull.friction, .softness = 1e9, .pieces = &slab_pieces, .piece_count = 1 };
            try expect(exports.world_add_body(&world, 1, &slab, &slab_at));
        },
    }
    const none: [max_slots]sim.Input = @splat(.{});
    for (0..25) |_| world.step(&none, dt);
    const car = &world.slots[0].d3;
    car.state.body.velocity = -car.state.body.axes[1] * @as(@Vector(3, f32), @splat(12));
    for (&car.state.wheels, car.car.wheels) |*wheel, fitted| wheel.spin = 12 / fitted.radius;
    var nearest = std.math.inf(f32);
    for (0..75) |_| {
        world.step(&none, dt);
        nearest = @min(nearest, car.state.body.position[1]);
    }
    const box_moved = switch (world.slots[1]) {
        .free => |free| @reduce(.Max, @abs(free.state.position - @as(@Vector(3, f32), slab_at.position))),
        else => 0,
    };
    return .{ .car = car.state.body, .nearest = nearest, .box_moved = box_moved };
}

// on its wheels the ground and tyres take part, so nothing keeps the momentum; a light slab is shoved along, and the
// heavier the slab the sooner the car stops, until it stops as at the wall
test "a car on its wheels into the same slab at rising masses stops sooner, to where the wall stops it" {
    const wall = try driveInto(.wall);
    var last_nearest = -std.math.inf(f32);
    for ([_]f32{ 10, 100, 1e3, 1e4, 1e5, 1e6, 1e8 }) |mass| {
        const into_slab = try driveInto(.{ .box = mass });
        try expect(into_slab.nearest >= last_nearest - 0.001);
        last_nearest = into_slab.nearest;
        if (mass <= 100) {
            try expect(-into_slab.car.velocity[1] > 10); // barely slowed
            try expect(into_slab.box_moved > 1); // shoved along
        }
        if (mass >= 1e5) {
            try expect(@abs(into_slab.nearest - wall.nearest) < 0.002);
            try expect(@reduce(.Max, @abs(into_slab.car.velocity - wall.car.velocity)) < 0.02);
            try expect(into_slab.box_moved < 0.01);
        }
    }
}

// level props: a 0.6 x 0.6 x 1.2 m post, tall enough for the hatch's hull to meet (its wheels meet no prop yet:
// wheel-cast), of a mass, sleeping again after 0.5 s under 0.1 m/s and 0.1 rad/s
const post_corners = [8][3]f32{
    .{ -0.3, -0.3, -0.6 }, .{ 0.3, -0.3, -0.6 }, .{ -0.3, 0.3, -0.6 }, .{ 0.3, 0.3, -0.6 },
    .{ -0.3, -0.3, 0.6 },  .{ 0.3, -0.3, 0.6 },  .{ -0.3, 0.3, 0.6 },  .{ 0.3, 0.3, 0.6 },
};
const post_pieces = [1]exports.Piece{.{ .corners = &post_corners, .corner_count = post_corners.len }};
const post_rest = 0.65; // m, its centre on the track: half its core, its margin, the track's

fn propModel(mass: f32) exports.PropModel {
    const inertia = @Vector(3, f32){ 0.36 + 1.44, 0.36 + 1.44, 0.36 + 0.36 } * @as(@Vector(3, f32), @splat(mass / 12));
    const body: exports.FreeBody = .{ .mass = mass, .inertia = inertia, .margin = 0.03, .friction = 0.6, .softness = 1000, .pieces = &post_pieces, .piece_count = 1 };
    return .{ .body = body, .settle = @intFromEnum(exports.Settle.after), .delay = 0.5, .speed = 0.1, .spin = 0.1, .ground = true };
}

fn placeAt(model: u32, x: f32, y: f32, z: f32) exports.PropPlacement {
    return .{ .model = model, .position = .{ x, y, z }, .axes = .{ .{ 1, 0, 0 }, .{ 0, 1, 0 }, .{ 0, 0, 1 } } };
}

// the slot the prop is awake in
fn propSlot(world: *const World, index: u32) ?u32 {
    return switch (world.props.places[index]) {
        .placed, .asleep => null,
        .awake => |slot| slot,
    };
}

// the hatch from poses[0], settled, then coasting along -y at 12 m/s, with props on the ground ahead
fn coastAtProps(world: *World, models: []const exports.PropModel, placements: []const exports.PropPlacement) !void {
    try world.level.setTrack(try level());
    try expect(exports.world_add_d3_car(world, 0, hatch_path, &poses[0]));
    try expect(exports.world_set_props(world, models.ptr, @intCast(models.len), placements.ptr, @intCast(placements.len)));
    const none: [max_slots]sim.Input = @splat(.{});
    for (0..25) |_| world.step(none[0..world.slots.len], dt);
    const car = &world.slots[0].d3;
    car.state.body.velocity = -car.state.body.axes[1] * @as(@Vector(3, f32), @splat(12));
    for (&car.state.wheels, car.car.wheels) |*wheel, fitted| wheel.spin = 12 / fitted.radius;
}

fn carSpeed(world: *const World) f32 {
    return -world.slots[0].d3.state.body.velocity[1];
}

test "a car wakes a sleeping prop into a slot: a light one is shoved along, a heavy one stops it" {
    for ([_]f32{ 25, 4000 }) |mass| {
        var world = try World.init(max_slots);
        defer world.deinit();
        try coastAtProps(&world, &.{propModel(mass)}, &.{placeAt(0, 0, -8, post_rest)});
        try expect(propSlot(&world, 0) == null);
        const none: [max_slots]sim.Input = @splat(.{});
        for (0..25) |_| world.step(&none, dt);
        try expect(propSlot(&world, 0) != null);
        var state: sim.State = undefined;
        try expect(exports.world_get_prop_state(&world, 0, &state));
        if (mass < 100) {
            try expect(carSpeed(&world) > 10);
            try expect(state.position[1] < -10); // shoved
        } else {
            try expect(carSpeed(&world) < 4);
        }
    }
}

test "with no slot open a prop stays asleep, a static the car stops at" {
    var world = try World.init(1); // the car's
    defer world.deinit();
    try coastAtProps(&world, &.{propModel(25)}, &.{placeAt(0, 0, -8, post_rest)});
    const none: [1]sim.Input = @splat(.{});
    for (0..50) |_| world.step(&none, dt);
    try expect(propSlot(&world, 0) == null);
    try expect(@abs(carSpeed(&world)) < 0.5);
    try expect(world.props.places[0] == .placed);
}

test "a woken prop settles and sleeps again where it lies, handing its slot back" {
    var world = try World.init(max_slots);
    defer world.deinit();
    try world.level.setTrack(try level());
    try expect(exports.world_set_props(&world, &[_]exports.PropModel{propModel(25)}, 1, &[_]exports.PropPlacement{placeAt(0, 0, -2.5, post_rest)}, 1));
    var sliding = boxAt(0, 0, box_rest);
    sliding.velocity[1] = -6;
    try expect(exports.world_add_body(&world, 0, &box, &sliding)); // knocks it, both slide on and stop apart
    const none: [max_slots]sim.Input = @splat(.{});
    var woke = false;
    for (0..150) |_| {
        world.step(&none, dt);
        woke = woke or propSlot(&world, 0) != null;
    }
    try expect(woke);
    try expect(propSlot(&world, 0) == null); // asleep again
    for (world.slots[1..]) |slot| try expect(slot == .open);
    const pose = world.props.places[0].asleep;
    try expect(pose.position[1] < -2.6); // where it was knocked to
    try expect(@abs(pose.position[2] - post_rest) < 0.03);
}

test "a prop shoved into another wakes it" {
    var world = try World.init(max_slots);
    defer world.deinit();
    var placements: [5]exports.PropPlacement = undefined;
    for (&placements, 0..) |*placement, index| placement.* = placeAt(0, 0, -8 - 1.0 * @as(f32, @floatFromInt(index)), post_rest);
    try coastAtProps(&world, &.{propModel(25)}, &placements);
    const none: [max_slots]sim.Input = @splat(.{});
    var woken: usize = 0;
    for (0..40) |_| world.step(&none, dt);
    for (0..placements.len) |index| {
        var state: sim.State = undefined;
        try expect(exports.world_get_prop_state(&world, @intCast(index), &state));
        if (state.position[1] < placements[index].position[1] - 0.1) woken += 1;
    }
    try expect(woken >= 3);
}

test "a loose body rests on a sleeping prop and never wakes it" {
    var world = try World.init(max_slots);
    defer world.deinit();
    try world.level.setTrack(try level());
    try expect(exports.world_set_props(&world, &[_]exports.PropModel{propModel(25)}, 1, &[_]exports.PropPlacement{placeAt(0, 0, 0, post_rest)}, 1));
    try expect(exports.world_add_loose_body(&world, 0, &box, &boxAt(0, 0, 1.6)));
    const none: [max_slots]sim.Input = @splat(.{});
    for (0..100) |_| {
        world.step(&none, dt);
        world.stepLoose(dt);
        try expect(propSlot(&world, 0) == null);
    }
    var state: sim.State = undefined;
    try expect(exports.world_get_loose_state(&world, 0, &state));
    try expect(state.position[2] > 1.3); // on top of the post
}

// a box slid into a post: the post wakes by step 15, is shoved and sleeps again, moved, by step 150
fn knockedPost(world: *World) !void {
    try world.level.setTrack(try level());
    try expect(exports.world_set_props(world, &[_]exports.PropModel{propModel(25)}, 1, &[_]exports.PropPlacement{placeAt(0, 0, -2.5, post_rest)}, 1));
    var sliding = boxAt(0, 0, box_rest);
    sliding.velocity[1] = -6;
    try expect(exports.world_add_body(world, 0, &box, &sliding));
}

fn saveWorld(world: *const World, out: *[max_snapshot_size]u8) []u8 {
    const size = world.snapshotSize();
    world.snapshot(out[0..size]);
    return out[0..size];
}

test "a rollback crosses a wake and a sleep: from before the prop woke and from while it was awake, the same bits" {
    var world = try World.init(max_slots);
    defer world.deinit();
    try knockedPost(&world);
    const none: [max_slots]sim.Input = @splat(.{});
    var before_buffer: [max_snapshot_size]u8 = undefined;
    const before = saveWorld(&world, &before_buffer);
    var awake_buffer: [max_snapshot_size]u8 = undefined;
    var awake: []u8 = &.{};
    var hashes: [150]u64 = undefined;
    for (&hashes, 0..) |*hash, step| {
        world.step(&none, dt);
        hash.* = world.hash();
        if (step == 20) {
            try expect(propSlot(&world, 0) != null);
            awake = saveWorld(&world, &awake_buffer);
        }
    }
    try expect(world.props.places[0] == .asleep); // moved, its slot open again
    var after_buffer: [max_snapshot_size]u8 = undefined;
    const after = saveWorld(&world, &after_buffer);

    try expect(world.restore(before));
    try expect(world.props.places[0] == .placed);
    for (hashes) |hash| {
        world.step(&none, dt);
        try expect(world.hash() == hash);
    }
    try expect(world.restore(awake));
    try expect(propSlot(&world, 0) != null);
    for (hashes[21..]) |hash| {
        world.step(&none, dt);
        try expect(world.hash() == hash);
    }
    try expect(world.restore(before));
    try expect(world.restore(after)); // forward again: asleep where it was moved to
    try expect(world.hash() == hashes[hashes.len - 1]);
    try expect(world.props.places[0] == .asleep);
}

test "a restore refuses a prop past the props or named twice, a car's slot as a prop's, and changes nothing" {
    var world = try World.init(4);
    defer world.deinit();
    try world.level.setTrack(try level());
    const placements = [_]exports.PropPlacement{ placeAt(0, 0, -20, post_rest), placeAt(0, 4, -20, post_rest), placeAt(0, 8, -20, post_rest) };
    try expect(exports.world_set_props(&world, &[_]exports.PropModel{propModel(25)}, 1, &placements, placements.len));
    try expect(exports.world_add_body(&world, 0, &box, &boxAt(0, 0, box_rest)));
    var moved = world.props.placements[2];
    moved.position[0] += 1;
    world.props.places[2] = .{ .asleep = moved };
    world.slots[1] = .{ .prop = .{ .index = 1, .state = world.props.placements[1], .still = 0 } };
    world.props.places[1] = .{ .awake = 1 };
    var good_buffer: [max_snapshot_size]u8 = undefined;
    const good = saveWorld(&world, &good_buffer);
    const hash = world.hash();
    const pose_size = pack.packedSize(root.body.State);
    const slots_size = good.len - 4 - (4 + pose_size); // then the count and one moved prop
    const prop_at = 1 + pose_size; // slot 1's kind byte
    var bytes: [max_snapshot_size]u8 = undefined;

    @memcpy(bytes[0..good.len], good);
    std.mem.writeInt(u32, bytes[prop_at + 1 ..][0..4], 3, .little); // past the props
    try expect(!world.restore(bytes[0..good.len]));
    @memcpy(bytes[0..good.len], good);
    std.mem.writeInt(u32, bytes[slots_size + 4 ..][0..4], 1, .little); // the awake prop again, as moved
    try expect(!world.restore(bytes[0..good.len]));
    @memcpy(bytes[0..good.len], good);
    bytes[0] = 4; // the solid body's slot as a prop's
    try expect(!world.restore(bytes[0..good.len]));
    @memcpy(bytes[0..good.len], good);
    std.mem.writeInt(u32, bytes[slots_size..][0..4], 2, .little); // two moved props, one there
    try expect(!world.restore(bytes[0..good.len]));
    try expect(!world.restore(good[0 .. good.len - 1]));
    @memcpy(bytes[0..good.len], good);
    bytes[good.len] = 0;
    try expect(!world.restore(bytes[0 .. good.len + 1]));
    try expect(world.hash() == hash);
    try expect(world.restore(good));
    try expect(world.hash() == hash);
    world.props.places[2].asleep.position[0] += 1; // a moved prop's pose is in the hash
    try expect(world.hash() != hash);
}

test "the C ABI refuses props it cannot step and a prop's slot to remove" {
    var world = try World.init(max_slots);
    defer world.deinit();
    const good = [_]exports.PropModel{propModel(25)};
    const at = [_]exports.PropPlacement{placeAt(0, 0, 0, post_rest)};
    try expect(!exports.world_set_props(null, &good, 1, &at, 1));
    try expect(!exports.world_set_props(&world, null, 1, &at, 1));
    try expect(!exports.world_set_props(&world, &good, 1, null, 1));
    try expect(!exports.world_set_props(&world, &good, 0, &at, 1));
    try expect(!exports.world_set_props(&world, &good, 1, &at, exports.max_props + 1));
    var past = at;
    past[0].model = 1;
    try expect(!exports.world_set_props(&world, &good, 1, &past, 1));
    var not_finite = at;
    not_finite[0].position[0] = std.math.nan(f32);
    try expect(!exports.world_set_props(&world, &good, 1, &not_finite, 1));
    var bad_settle = good;
    bad_settle[0].settle = 2;
    try expect(!exports.world_set_props(&world, &bad_settle, 1, &at, 1));
    var negative = good;
    negative[0].delay = -1;
    try expect(!exports.world_set_props(&world, &negative, 1, &at, 1));
    var no_mass = good;
    no_mass[0].body.mass = 0;
    try expect(!exports.world_set_props(&world, &no_mass, 1, &at, 1));
    try expect(world.props.places.len == 0);
    try expect(exports.world_set_props(&world, &good, 1, &at, 1));
    var state: sim.State = undefined;
    try expect(!exports.world_get_prop_state(&world, 1, &state));
    var index: u32 = undefined;
    try expect(!exports.world_slot_prop(&world, 0, &index)); // open
    try world.level.setTrack(try level());
    try expect(exports.world_add_body(&world, 0, &box, &boxAt(0, 0, 1.6))); // dropped on it: its weight keeps it awake
    const none: [max_slots]sim.Input = @splat(.{});
    for (0..30) |_| world.step(&none, dt);
    const slot = propSlot(&world, 0) orelse return error.TestUnexpectedResult;
    try expect(exports.world_slot_prop(&world, slot, &index) and index == 0);
    try expect(!exports.world_remove(&world, slot));
}

// positions m, velocities m/s and spins rad/s within tolerance
fn expectNear(first: root.body.State, second: root.body.State, tolerance: f32) !void {
    for ([_][2]@Vector(3, f32){ .{ first.position, second.position }, .{ first.velocity, second.velocity }, .{ first.angular_velocity, second.angular_velocity } }) |both| {
        try expect(@reduce(.Max, @abs(both[0] - both[1])) < tolerance);
    }
}

// two 50 m strips side by side along y, sharing the edge at x = 0: surface 0 left of it, surface 1 right
fn strips(surface: u32) [4]exports.LevelTriangle {
    return .{
        .{ .corners = .{ .{ -50, 50, 0 }, .{ -50, -50, 0 }, .{ 0, 50, 0 } }, .surface = 0 },
        .{ .corners = .{ .{ 0, 50, 0 }, .{ -50, -50, 0 }, .{ 0, -50, 0 } }, .surface = 0 },
        .{ .corners = .{ .{ 0, 50, 0 }, .{ 0, -50, 0 }, .{ 50, 50, 0 } }, .surface = surface },
        .{ .corners = .{ .{ 50, 50, 0 }, .{ 0, -50, 0 }, .{ 50, -50, 0 } }, .surface = surface },
    };
}

test "a level handed over as triangles holds bodies up, each surface with its own friction" {
    var world = try World.init(max_slots);
    defer world.deinit();
    const surfaces = [_]exports.LevelSurface{ .{ .friction = 0.1, .softness = std.math.inf(f32) }, .{ .friction = 1.0, .softness = std.math.inf(f32) } };
    const triangles = strips(1);
    try expect(exports.world_set_triangles(&world, &triangles, triangles.len, &surfaces, surfaces.len));
    try expect(world.level.tyres == .own);
    for ([_]f32{ -10, 10 }, 0..) |x, slot| {
        var sliding = boxAt(x, 0, box_rest);
        sliding.velocity[1] = -5;
        try expect(exports.world_add_body(&world, @intCast(slot), &box, &sliding));
    }
    const none: [max_slots]sim.Input = @splat(.{});
    for (0..60) |_| world.step(&none, dt);
    var slick: sim.State = undefined;
    var rough: sim.State = undefined;
    try expect(exports.world_get_state(&world, 0, &slick));
    try expect(exports.world_get_state(&world, 1, &rough));
    try expectRestsAt(slick, box_rest);
    try expectRestsAt(rough, box_rest);
    try expect(slick.position[1] < rough.position[1] - 1); // slid farther on the slick strip
}

test "the C ABI refuses triangles it cannot file and changes nothing; a D3 car and such a level never meet" {
    var world = try World.init(max_slots);
    defer world.deinit();
    const surfaces = [_]exports.LevelSurface{.{ .friction = 0.5, .softness = std.math.inf(f32) }};
    const good = strips(0);
    try expect(!exports.world_set_triangles(null, &good, good.len, &surfaces, 1));
    try expect(!exports.world_set_triangles(&world, null, good.len, &surfaces, 1));
    try expect(!exports.world_set_triangles(&world, &good, good.len, null, 1));
    try expect(!exports.world_set_triangles(&world, &good, 0, &surfaces, 1));
    try expect(!exports.world_set_triangles(&world, &good, good.len, &surfaces, 0));
    try expect(!exports.world_set_triangles(&world, &good, exports.max_level_triangles + 1, &surfaces, 1));
    var past = good;
    past[0].surface = 1;
    try expect(!exports.world_set_triangles(&world, &past, past.len, &surfaces, 1));
    var not_finite = good;
    not_finite[1].corners[2][0] = std.math.nan(f32);
    try expect(!exports.world_set_triangles(&world, &not_finite, not_finite.len, &surfaces, 1));
    var far = good;
    far[1].corners[2][0] = 2 * exports.max_level_extent;
    try expect(!exports.world_set_triangles(&world, &far, far.len, &surfaces, 1));
    var no_area = good;
    no_area[2].corners[2] = no_area[2].corners[1];
    try expect(!exports.world_set_triangles(&world, &no_area, no_area.len, &surfaces, 1));
    const huge = [1]exports.LevelTriangle{.{ .corners = .{ .{ -1e5, -1e5, 0 }, .{ 1e5, -1e5, 0 }, .{ 0, 1e5, 0 } }, .surface = 0 }}; // 625 million cells
    try expect(!exports.world_set_triangles(&world, &huge, 1, &surfaces, 1));
    for ([_]exports.LevelSurface{ .{ .friction = -0.1, .softness = 1 }, .{ .friction = std.math.inf(f32), .softness = 1 }, .{ .friction = 0.5, .softness = 0 }, .{ .friction = 0.5, .softness = std.math.nan(f32) } }) |bad| {
        try expect(!exports.world_set_triangles(&world, &good, good.len, &.{bad}, 1));
    }
    try expect(world.level.track == null); // nothing changed

    try expect(exports.world_add_d3_car(&world, 0, hatch_path, &poses[0]));
    try expect(!exports.world_set_triangles(&world, &good, good.len, &surfaces, 1)); // the hatch's wheels need a track's materials
    try expect(world.level.track == null);
    try expect(exports.world_remove(&world, 0));
    try expect(exports.world_set_triangles(&world, &good, good.len, &surfaces, 1));
    try expect(!exports.world_add_d3_car(&world, 0, hatch_path, &poses[0]));
    try expect(!exports.world_add_dr1_car(&world, 0, coupe_path, materials_path, &mixed_poses[1]));
}

fn castDown(world: *World, x: f32, y: f32) !exports.WorldCast {
    var hit: exports.WorldCast = undefined;
    var found: bool = undefined;
    try expect(exports.world_cast(world, &.{ x, y, 3 }, &.{ x, y, -1 }, &hit, &found));
    try expect(found);
    return hit;
}

const box_top = box_rest + 0.17 + 0.03; // its core's top and its margin

test "a cast finds the nearest face: the level's triangle, a body's top with its motion, a sleeping prop" {
    var world = try World.init(max_slots);
    defer world.deinit();
    const surfaces = [_]exports.LevelSurface{.{ .friction = 0.5, .softness = std.math.inf(f32) }};
    const triangles = strips(0);
    try expect(exports.world_set_triangles(&world, &triangles, triangles.len, &surfaces, 1));
    try expect(exports.world_set_props(&world, &[_]exports.PropModel{propModel(25)}, 1, &[_]exports.PropPlacement{placeAt(0, 5, 5, post_rest)}, 1));
    var moving = boxAt(0, 0, box_rest);
    moving.velocity = .{ 2, 0, 0 };
    try expect(exports.world_add_body(&world, 0, &box, &moving));
    try expect(exports.world_add_loose_body(&world, 0, &box, &boxAt(-5, 0, box_rest)));

    const ground = try castDown(&world, 5, 0);
    try expect(ground.on == @intFromEnum(exports.CastOn.level) and ground.index == 2); // the right strip's first
    try expect(@abs(ground.fraction - 0.75) < 1e-5 and ground.normal[2] == 1);

    const top = try castDown(&world, 0.1, 0.1);
    try expect(top.on == @intFromEnum(exports.CastOn.slot) and top.index == 0);
    try expect(@abs(top.point[2] - box_top) < 1e-3 and top.normal[2] > 0.999);
    try expect(@abs(top.velocity[0] - 2) < 1e-5);

    const post = try castDown(&world, 5, 5);
    try expect(post.on == @intFromEnum(exports.CastOn.prop) and post.index == 0);
    try expect(@abs(post.point[2] - (post_rest + 0.6 + 0.03)) < 1e-3 and post.velocity[0] == 0);

    const loose = try castDown(&world, -5, 0);
    try expect(loose.on == @intFromEnum(exports.CastOn.level)); // a loose body is never ground

    const past = try castDown(&world, 0.22 + 0.03 + 0.05, 0); // beside the box, past its margin
    try expect(past.on == @intFromEnum(exports.CastOn.level));

    var hit: exports.WorldCast = undefined;
    var found: bool = undefined;
    try expect(exports.world_cast(&world, &.{ 0, 0, box_rest }, &.{ 0, 0, -1 }, &hit, &found) and found); // from inside the box
    try expect(hit.on == @intFromEnum(exports.CastOn.level));
    try expect(exports.world_cast(&world, &.{ 80, 0, 3 }, &.{ 80, 0, -1 }, &hit, &found) and !found); // off the level
    try expect(exports.world_cast(&world, &.{ 5, 0, -1 }, &.{ 5, 0, 3 }, &hit, &found) and !found); // up through the level's back
}

test "casts go through a prop that is no ground, asleep and awake, and find one that is" {
    for ([2]bool{ true, false }) |ground| {
        var world = try World.init(max_slots);
        defer world.deinit();
        var model = propModel(25);
        model.ground = ground;
        try world.level.setTrack(try level());
        try expect(exports.world_set_props(&world, &[_]exports.PropModel{model}, 1, &[_]exports.PropPlacement{placeAt(0, 0, -2.5, post_rest)}, 1));
        const asleep = try castDown(&world, 0, -2.5);
        try expect(asleep.on == @intFromEnum(if (ground) exports.CastOn.prop else exports.CastOn.level));
        var sliding = boxAt(0, 0, box_rest);
        sliding.velocity[1] = -6;
        try expect(exports.world_add_body(&world, 0, &box, &sliding));
        const none: [max_slots]sim.Input = @splat(.{});
        for (0..15) |_| world.step(&none, dt);
        try expect(propSlot(&world, 0) != null);
        var state: sim.State = undefined;
        try expect(exports.world_get_prop_state(&world, 0, &state));
        const awake = try castDown(&world, state.position[0], state.position[1]);
        try expect(awake.on == @intFromEnum(if (ground) exports.CastOn.slot else exports.CastOn.level));
    }
}

test "a slot's own body is never its ground, and it stands only on kinds it meets" {
    var world = try World.init(max_slots);
    defer world.deinit();
    const surfaces = [_]exports.LevelSurface{.{ .friction = 0.5, .softness = std.math.inf(f32) }};
    const triangles = strips(0);
    try expect(exports.world_set_triangles(&world, &triangles, triangles.len, &surfaces, 1));
    try expect(exports.world_add_body(&world, 0, &box, &boxAt(0, 0, box_rest)));
    try expect(exports.world_add_body(&world, 1, &box, &boxAt(0, 0, 2)));
    var hit: exports.WorldCast = undefined;
    var found: bool = undefined;
    try expect(exports.world_cast_for_slot(&world, 0, &.{ 0, 0, 1 }, &.{ 0, 0, -1 }, &hit, &found) and found);
    try expect(hit.on == @intFromEnum(exports.CastOn.level)); // through its own body
    try expect(exports.world_cast_for_slot(&world, 1, &.{ 0, 0, 1.5 }, &.{ 0, 0, -1 }, &hit, &found) and found);
    try expect(hit.on == @intFromEnum(exports.CastOn.slot) and hit.index == 0);
    try expect(exports.world_set_kinds_meet(&world, @intFromEnum(root.contact.Kind.free), @intFromEnum(root.contact.Kind.free), false));
    try expect(exports.world_cast_for_slot(&world, 1, &.{ 0, 0, 1.5 }, &.{ 0, 0, -1 }, &hit, &found) and found);
    try expect(hit.on == @intFromEnum(exports.CastOn.level));
    try expect(exports.world_cast(&world, &.{ 0, 0, 1.5 }, &.{ 0, 0, -1 }, &hit, &found) and found);
    try expect(hit.on == @intFromEnum(exports.CastOn.slot)); // anyone's cast stands on every body

    try expect(!exports.world_cast(null, &.{ 0, 0, 1 }, &.{ 0, 0, -1 }, &hit, &found));
    try expect(!exports.world_cast(&world, null, &.{ 0, 0, -1 }, &hit, &found));
    try expect(!exports.world_cast(&world, &.{ 0, 0, 1 }, &.{ 0, 0, -1 }, null, &found));
    try expect(!exports.world_cast(&world, &.{ 0, 0, 1 }, &.{ 0, 0, -1 }, &hit, null));
    try expect(!exports.world_cast(&world, &.{ std.math.nan(f32), 0, 1 }, &.{ 0, 0, -1 }, &hit, &found));
    try expect(!exports.world_cast(&world, &.{ 0, 0, 1 }, &.{ 0, 0, -1 - exports.max_cast_length }, &hit, &found));
    try expect(!exports.world_cast_for_slot(&world, 2, &.{ 0, 0, 1 }, &.{ 0, 0, -1 }, &hit, &found)); // open
    try expect(!exports.world_cast_for_slot(&world, max_slots, &.{ 0, 0, 1 }, &.{ 0, 0, -1 }, &hit, &found));
}

// the test as the hosted cars' host, slots[i] held along -y at along[i] when given: each car's vehicle step up to its
// new velocity is gravity and the hold; then the world's step; then each one's move
fn stepHosted(world: *World, slots: []const u32, along: []const ?f32) !void {
    for (slots, along) |slot, speed| {
        var body = try hostedBody(world, slot);
        body.velocity[2] -= 9.81 * dt;
        if (speed) |held| body.velocity[1] = held;
        try setHosted(world, slot, body);
    }
    const none: [max_slots]sim.Input = @splat(.{});
    world.step(&none, dt);
    for (slots) |slot| try setHosted(world, slot, root.body.advance(try hostedBody(world, slot), dt));
}

fn hostedBody(world: *const World, slot: u32) !root.body.State {
    var state: sim.State = undefined;
    try expect(exports.world_get_state(world, slot, &state));
    return sim.fromAbi(state);
}

fn setHosted(world: *World, slot: u32, body: root.body.State) !void {
    const state = sim.toAbi(body);
    try expect(exports.world_set_hosted_state(world, slot, &state));
}

test "a hosted car moves only as its host moves it, and the world holds it on the track" {
    var world = try World.init(max_slots);
    defer world.deinit();
    try world.level.setTrack(try level());
    try expect(exports.world_add_hosted_car(&world, 0, &box, &boxAt(0, 0, 1)));
    const none: [max_slots]sim.Input = @splat(.{});
    const before = sim.toAbi(try hostedBody(&world, 0)); // the C form: the vectors' padding is no state
    world.step(&none, dt); // in the air: nothing to solve, nothing moves it
    const after = sim.toAbi(try hostedBody(&world, 0));
    try expect(std.mem.eql(u8, std.mem.asBytes(&before), std.mem.asBytes(&after)));
    for (0..100) |_| try stepHosted(&world, &.{0}, &.{null});
    var state: sim.State = undefined;
    try expect(exports.world_get_state(&world, 0, &state));
    try expectRestsAt(state, box_rest);
}

// a hosted car in slot 0 held at 3 m/s along -y into a body in slot 1, 3 m on, of kind
fn hostedInto(world: *World, kind: enum { solid, hosted }) !void {
    try world.level.setTrack(try level());
    try expect(exports.world_add_hosted_car(world, 0, &box, &boxAt(0, 0, box_rest)));
    try expect(switch (kind) {
        .solid => exports.world_add_body(world, 1, &box, &boxAt(0, -3, box_rest)),
        .hosted => exports.world_add_hosted_car(world, 1, &box, &boxAt(0, -3, box_rest)),
    });
}

// steps the cars of hostedInto, the struck one too when it is hosted; true: slot 0 hit slot 1
fn hostedRun(world: *World, struck: enum { solid, hosted }) !bool {
    var hit = false;
    for (0..60) |_| {
        switch (struck) {
            .solid => try stepHosted(world, &.{0}, &.{-3}),
            .hosted => try stepHosted(world, &.{ 0, 1 }, &.{ -3, null }),
        }
        for (world.hits[0..world.hit_count]) |each| hit = hit or (each.first == 0 and each.second == 1);
    }
    return hit;
}

test "a hosted car pushes a solid body, and the hit names its slot" {
    var world = try World.init(max_slots);
    defer world.deinit();
    try hostedInto(&world, .solid);
    try expect(try hostedRun(&world, .solid));
    var state: sim.State = undefined;
    try expect(exports.world_get_state(&world, 1, &state));
    try expect(state.position[1] < -3.5);
}

test "a hosted car is a car: with car on car off it passes through another, on it pushes it" {
    for ([2]bool{ false, true }) |meet| {
        var world = try World.init(max_slots);
        defer world.deinit();
        try hostedInto(&world, .hosted);
        try expect(exports.world_set_kinds_meet(&world, @intFromEnum(root.contact.Kind.car), @intFromEnum(root.contact.Kind.car), meet));
        try expect(try hostedRun(&world, .hosted) == meet);
        var state: sim.State = undefined;
        try expect(exports.world_get_state(&world, 1, &state));
        try expect((state.position[1] < -3.2) == meet);
    }
}

test "a restored world with a hosted car runs the same bits" {
    var world = try World.init(max_slots);
    defer world.deinit();
    try hostedInto(&world, .solid);
    for (0..10) |_| try stepHosted(&world, &.{0}, &.{-3});
    var size: u32 = undefined;
    try expect(exports.world_snapshot_size(&world, &size));
    var saved: [max_snapshot_size]u8 = undefined;
    try expect(exports.world_snapshot(&world, &saved, size));
    var first: [40]u64 = undefined;
    for (&first) |*hash| {
        try stepHosted(&world, &.{0}, &.{-3});
        try expect(exports.world_hash(&world, hash));
    }
    try expect(exports.world_restore(&world, &saved, size));
    for (first) |hash| {
        try stepHosted(&world, &.{0}, &.{-3});
        var again: u64 = undefined;
        try expect(exports.world_hash(&world, &again));
        try expect(again == hash);
    }
}

test "the C ABI refuses a hosted car it cannot step, and a state for a slot not a hosted car's" {
    var world = try World.init(max_slots);
    defer world.deinit();
    const pose = boxAt(0, 0, 1);
    try expect(!exports.world_add_hosted_car(null, 0, &box, &pose));
    try expect(!exports.world_add_hosted_car(&world, 0, null, &pose));
    try expect(!exports.world_add_hosted_car(&world, 0, &box, null));
    try expect(!exports.world_add_hosted_car(&world, max_slots, &box, &pose));
    try expect(exports.world_add_hosted_car(&world, 0, &box, &pose));
    try expect(!exports.world_add_hosted_car(&world, 0, &box, &pose)); // taken
    try expect(exports.world_add_body(&world, 1, &box, &pose));
    try expect(!exports.world_set_hosted_state(null, 0, &pose));
    try expect(!exports.world_set_hosted_state(&world, 0, null));
    try expect(!exports.world_set_hosted_state(&world, 1, &pose)); // a solid body's
    try expect(!exports.world_set_hosted_state(&world, 2, &pose)); // open
    try expect(!exports.world_set_hosted_state(&world, max_slots, &pose));
    var bad = pose;
    bad.velocity[0] = std.math.nan(f32);
    try expect(!exports.world_set_hosted_state(&world, 0, &bad));
    var state: sim.State = undefined;
    try expect(exports.world_get_state(&world, 0, &state));
    try expect(std.mem.eql(u8, std.mem.asBytes(&state), std.mem.asBytes(&pose)));
    try expect(exports.world_remove(&world, 0));
    try expect(!exports.world_set_hosted_state(&world, 0, &pose));
}

// the heading's angle from +x, counter-clockwise; the hatch faces -y in its body frame
fn heading(state: root.body.State) f32 {
    return std.math.atan2(-state.axes[1][1], -state.axes[1][0]);
}

// 50 mph at 45 degrees to the wall: past its crush speed the front gives way and slides, so the hull is turned along
// the wall and leaves along it. Rigid, the corner holds the full friction of the hit and the car spins about it
test "a hard glancing hit past the crush speed slides along the wall; a rigid hull pins its corner and spins" {
    const crushed = (try flyInto(.wall, .{ .turn_degrees = 45, .speed = 22.4, .along = true, .steps = 30 })).car;
    try expect(@abs(heading(crushed)) < std.math.degreesToRadians(3.0)); // along +x, the wall's way
    try expect(crushed.velocity[0] > 8);
    const rigid = (try flyInto(.wall, .{ .turn_degrees = 45, .speed = 22.4, .along = true, .crush_speed = std.math.inf(f32), .steps = 30 })).car;
    try expect(heading(rigid) < std.math.degreesToRadians(-90.0)); // turned the other way, past square to the wall
}

// 8 m/s at 10 degrees to the wall closes at 1.4 m/s: under the crush speed, the scrape is the rigid one to the bit
test "a scrape under the crush speed is untouched by it" {
    const start: Start = .{ .turn_degrees = 80, .speed = 8, .along = true, .steps = 120 };
    var rigid_start = start;
    rigid_start.crush_speed = std.math.inf(f32);
    const rigid = (try flyInto(.wall, rigid_start)).car;
    const crushed = (try flyInto(.wall, start)).car;
    try expect(@reduce(.Max, @abs(rigid.velocity)) < 7.5); // it rubbed the wall
    try expect(std.meta.eql(rigid, crushed));
}
