// Car against car on two made-up hatches (sim/data/cars/hatch.zon): where contacts must come out, which way, and
// that the solve keeps the cars apart.
// The hatch: body x ±0.7, y -1.95..1.85 (its front at -y), z -0.07..0.25; cabin to z 0.85; margin 0.1 m
const std = @import("std");
const fork = @import("fork");

const contact = fork.contact;
const solver = fork.solver;
const body = fork.body;
const V3 = fork.vec.V3;
const expect = std.testing.expect;
const expectApproxEqAbs = std.testing.expectApproxEqAbs;

const sim = fork.sim;
const hatch = sim.default_car;
const range = 2 * hatch.hull.?.margin;
const dt = sim.d3_dt;

const ahead = [3]V3{ .{ 1, 0, 0 }, .{ 0, 1, 0 }, .{ 0, 0, 1 } }; // forward along -y
const back = [3]V3{ .{ -1, 0, 0 }, .{ 0, -1, 0 }, .{ 0, 0, 1 } };
const across = [3]V3{ .{ 0, -1, 0 }, .{ 1, 0, 0 }, .{ 0, 0, 1 } }; // forward along -x

fn at(position: V3, axes: [3]V3) body.State {
    return .{ .position = position, .axes = axes, .velocity = @splat(0), .angular_velocity = @splat(0) };
}

fn car(state: *body.State) contact.Body {
    return .{ .rigid = hatch.rigid(), .hull = hatch.hull.?, .state = state };
}

fn collide(state_a: body.State, state_b: body.State, out: []contact.Pair) []contact.Pair {
    var copy_a = state_a;
    var copy_b = state_b;
    return contact.collide(&.{ car(&copy_a), car(&copy_b) }, out, dt);
}

// every contact: pair 0-1, normal n, depth about d
fn expectAll(pairs: []const contact.Pair, normal: V3, depth: f32) !void {
    try expect(pairs.len > 0);
    for (pairs) |pair| {
        try expect(pair.first == 0 and pair.second.body == 1);
        inline for (0..3) |axis_index| try expectApproxEqAbs(normal[axis_index], pair.contact.normal[axis_index], 1e-4);
        try expectApproxEqAbs(depth, pair.contact.depth, 1e-4);
    }
}

test "two cars apart by more than the margins: no contacts" {
    var out: [64]contact.Pair = undefined;
    try expect(collide(at(.{ 0, 0, 0 }, ahead), at(.{ 0, -(3.8 + range + 0.1), 0 }, ahead), &out).len == 0);
    try expect(collide(at(.{ 0, 0, 0 }, ahead), at(.{ 1.4 + range + 0.01, 0, 0 }, ahead), &out).len == 0);
}

test "nose to nose: the normal pushes a back, the depth is the overlap" {
    var out: [64]contact.Pair = undefined;
    const noses = 1.95 + 1.95;
    try expectAll(collide(at(.{ 0, 0, 0 }, ahead), at(.{ 0, -(noses + range - 0.04), 0 }, back), &out), .{ 0, 1, 0 }, 0.04);
    // the cores 3 cm into each other
    try expectAll(collide(at(.{ 0, 0, 0 }, ahead), at(.{ 0, -(noses - 0.03), 0 }, back), &out), .{ 0, 1, 0 }, range + 0.03);
}

test "side by side and T-bone: the normal points from b to a" {
    var out: [64]contact.Pair = undefined;
    try expectAll(collide(at(.{ 0, 0, 0 }, ahead), at(.{ 1.4 + range - 0.02, 0, 0 }, ahead), &out), .{ -1, 0, 0 }, 0.02);
    // a's nose into b's left side
    try expectAll(collide(at(.{ 0, 0, 0 }, ahead), at(.{ 0, -(1.95 + 0.7 + range - 0.03), 0 }, across), &out), .{ 0, 1, 0 }, 0.03);
}

test "a car on the roof of another: the top car's way out is up" {
    var out: [64]contact.Pair = undefined;
    const top = at(.{ 0, 0, 0.85 + 0.07 + range - 0.03 }, ahead);
    const bottom = at(.{ 0, 0, 0 }, ahead);
    try expectAll(collide(top, bottom, &out), .{ 0, 0, 1 }, 0.03);
    try expectAll(collide(bottom, top, &out), .{ 0, 0, -1 }, 0.03);
}

test "contacts stop at the length of out" {
    var out: [2]contact.Pair = undefined;
    try expect(collide(at(.{ 0, 0, 0 }, ahead), at(.{ 1.4 + range - 0.02, 0, 0 }, ahead), &out).len == 2);
}

// two free cars, no gravity: each step moves them, then finds and solves their contacts
const Run = struct { first: body.State, second: body.State, contact_step: ?usize = null, apart_step: ?usize = null };

fn run(state_a: body.State, state_b: body.State, steps: usize) Run {
    var result: Run = .{ .first = state_a, .second = state_b };
    for (0..steps) |step| {
        result.first = body.advance(result.first, dt);
        result.second = body.advance(result.second, dt);
        const list = [_]contact.Body{ car(&result.first), car(&result.second) };
        var out: [contact.max_contacts]contact.Pair = undefined;
        const pairs = contact.collide(&list, &out, dt);
        if (pairs.len > 0 and result.contact_step == null) result.contact_step = step;
        if (pairs.len == 0 and result.contact_step != null and result.apart_step == null) result.apart_step = step;
        var hits: [solver.max_hits]solver.Hit = undefined;
        _ = solver.solve(&list, pairs, dt, &hits);
    }
    return result;
}

fn moving(position: V3, axes: [3]V3, speed: f32) body.State {
    var state = at(position, axes);
    state.velocity = -axes[1] * @as(V3, @splat(speed));
    return state;
}

// two full cars on flat ground, a with the input: the deepest contact after each sim_collide_cars
fn together(sim_a: *sim.Sim, sim_b: *sim.Sim, input: sim.Input, steps: usize) !f32 {
    var worst: f32 = 0;
    for (0..steps) |_| {
        try expect(sim.sim_step(sim_a, &input, dt));
        try expect(sim.sim_step(sim_b, &.{}, dt));
        try expect(fork.exports.sim_collide_cars(&[_]?*sim.Sim{ sim_a, sim_b }, 2, dt));
        var out: [contact.max_contacts]contact.Pair = undefined;
        for (contact.collide(&.{ car(&sim_a.game.d3.body), car(&sim_b.game.d3.body) }, &out, dt)) |pair| worst = @max(worst, pair.contact.depth);
    }
    return worst;
}

test "head on at equal speed: the momentum stays, the cars separate" {
    const result = run(moving(.{ 0, 0, 0 }, ahead, 10), moving(.{ 0, -6, 0 }, back, 10), 50);
    const momentum = (result.first.velocity + result.second.velocity) * @as(V3, @splat(hatch.mass));
    inline for (0..3) |axis_index| try expectApproxEqAbs(0, momentum[axis_index], 0.01 * hatch.mass * 10);
    try expect(result.contact_step != null and result.apart_step != null);
}

test "a car pushes a car at rest from the side: no more than 5 cm in" {
    var pusher: sim.Sim = .{};
    pusher.game.d3.body.position = .{ -3, 0, 0.39 };
    pusher.game.d3.body.axes = .{ .{ 0, 1, 0 }, .{ -1, 0, 0 }, .{ 0, 0, 1 } }; // forward along +x
    var rest: sim.Sim = .{};
    const worst = try together(&pusher, &rest, .{ .throttle = 1, .gear = 1 }, 75);
    try expect(worst < 0.05);
    try expect(rest.game.d3.body.position[0] > 0.5); // pushed along
}

test "a car on the roof of another does not sink through" {
    var bottom: sim.Sim = .{};
    var top: sim.Sim = .{};
    top.game.d3.body.position[2] += 0.85 + 0.07 + range + 0.05;
    const worst = try together(&bottom, &top, .{}, 50);
    try expect(worst < 0.05);
    try expect(top.game.d3.body.position[2] - bottom.game.d3.body.position[2] > 0.85 + 0.07); // the cores stay apart
}

// a hatch on flat ground, settled, then rolling forward at km/h
fn launch(start_x: f32, start_y: f32, axes: [3]V3, kilometres_per_hour: f32) !sim.Sim {
    var launched: sim.Sim = .{};
    launched.game.d3.body.position = .{ start_x, start_y, 0.39 };
    launched.game.d3.body.axes = axes;
    for (0..25) |_| try expect(sim.sim_step(&launched, &.{}, dt));
    launched.game.d3.body.velocity = -axes[1] * @as(V3, @splat(kilometres_per_hour / 3.6));
    for (&launched.game.d3.wheels, hatch.wheels) |*wheel_state, fitted| wheel_state.spin = kilometres_per_hour / 3.6 / fitted.radius;
    return launched;
}

const Crash = struct {
    overlap: f32 = 0, // m, the deepest the cores went into each other
    low: f32 = std.math.inf(f32), // m, the lowest body centre
    passed: bool = false, // b went behind a along the line a saw it on at the start
    touching: bool = false, // at the end
};

// both coasting in neutral for 3 s
fn crash(sim_a: *sim.Sim, sim_b: *sim.Sim) !Crash {
    var result: Crash = .{};
    const line = sim_b.game.d3.body.position - sim_a.game.d3.body.position;
    for (0..75) |_| {
        try expect(sim.sim_step(sim_a, &.{}, dt));
        try expect(sim.sim_step(sim_b, &.{}, dt));
        const body_a = &sim_a.game.d3.body;
        const body_b = &sim_b.game.d3.body;
        result.overlap = @max(result.overlap, overlap(body_a, body_b)); // the vehicle step's move
        try expect(fork.exports.sim_collide_cars(&[_]?*sim.Sim{ sim_a, sim_b }, 2, dt));
        result.overlap = @max(result.overlap, overlap(body_a, body_b));
        var out: [contact.max_contacts]contact.Pair = undefined;
        result.touching = contact.collide(&.{ car(body_a), car(body_b) }, &out, 0).len > 0;
        result.low = @min(result.low, body_a.position[2], body_b.position[2]);
        result.passed = result.passed or fork.vec.dot(body_b.position - body_a.position, line) < 0;
    }
    return result;
}

// m, the deepest the cores of the two cars are in each other
fn overlap(state_a: *body.State, state_b: *body.State) f32 {
    var out: [contact.max_contacts]contact.Pair = undefined;
    var deepest_core: f32 = 0;
    for (contact.collide(&.{ car(state_a), car(state_b) }, &out, 0)) |pair| deepest_core = @max(deepest_core, pair.contact.depth - range);
    return deepest_core;
}

const speeds = [_]f32{ 36, 72, 100, 150, 200 };

test "head on at speed: no deep overlap, no fall, no pass" {
    for (speeds) |kilometres_per_hour| {
        var sim_a = try launch(0, 0, ahead, kilometres_per_hour);
        var sim_b = try launch(0, -40, back, kilometres_per_hour);
        try expectSafe(try crash(&sim_a, &sim_b), true);
    }
}

test "glancing at speed: no deep overlap, no fall, they spin away" {
    for (speeds) |kilometres_per_hour| {
        var sim_a = try launch(0, 0, ahead, kilometres_per_hour);
        var sim_b = try launch(0.7, -40, back, kilometres_per_hour); // half a car width
        const result = try crash(&sim_a, &sim_b);
        try expectSafe(result, false); // they may slide past each other
        try expect(!result.touching);
        try expect(@max(@abs(yaw(sim_a, ahead)), @abs(yaw(sim_b, back))) > 5);
    }
}

test "T-bone at 100 km/h into a parked car" {
    var sim_a = try launch(0, 0, ahead, 100);
    var sim_b = try launch(0, -30, across, 0);
    try expectSafe(try crash(&sim_a, &sim_b), true);
}

fn expectSafe(result: Crash, no_pass: bool) !void {
    try expect(result.overlap <= 0.1);
    try expect(result.low > 0); // above the ground
    if (no_pass) try expect(!result.passed);
}

// degrees the car turned from its start heading
fn yaw(car_sim: sim.Sim, start: [3]V3) f32 {
    const heading = -car_sim.game.d3.body.axes[1];
    const start_heading = -start[1];
    return std.math.radiansToDegrees(std.math.atan2(heading[1] * start_heading[0] - heading[0] * start_heading[1], heading[0] * start_heading[0] + heading[1] * start_heading[1]));
}

fn stateBits(state: body.State) [18]u32 {
    var out: [18]u32 = undefined;
    inline for (.{ state.position, state.axes[0], state.axes[1], state.axes[2], state.velocity, state.angular_velocity }, 0..) |vector, index| {
        const bits: @Vector(3, u32) = @bitCast(vector);
        out[3 * index ..][0..3].* = bits;
    }
    return out;
}

const Hits = struct { each: [hit_steps][solver.max_hits]solver.Hit = undefined, counts: [hit_steps]u32 = undefined };
const hit_steps = 25;

// the hits of each sim_collide_cars, all cars coasting in neutral
fn hitsOver(sims: []const ?*sim.Sim) !Hits {
    var hits: Hits = .{};
    for (&hits.each, &hits.counts) |*out, *count| {
        for (sims) |car_sim| try expect(sim.sim_step(car_sim, &.{}, dt));
        try expect(fork.exports.sim_collide_cars(sims.ptr, @intCast(sims.len), dt));
        try expect(fork.exports.sim_hits(out, solver.max_hits, count));
    }
    return hits;
}

test "head on at 36 km/h each: one hit per step, a large impulse in the contact step" {
    var sim_a = try launch(0, 0, ahead, 36);
    var sim_b = try launch(0, -12, back, 36);
    const hits = try hitsOver(&.{ &sim_a, &sim_b });
    var peak: solver.Hit = .{ .first = 0, .second = 0, .impulse = 0, .speed = 0 };
    for (hits.each, hits.counts) |step_hits, hit_count| {
        try expect(hit_count <= 1);
        if (hit_count == 1) {
            try expect(step_hits[0].first == 0 and step_hits[0].second == 1 and step_hits[0].impulse > 0);
            if (step_hits[0].impulse > peak.impulse) peak = step_hits[0];
        }
    }
    try expect(peak.impulse > 5 * hatch.mass); // half of what stops both: reduced mass m/2 times 20 m/s
    try expect(peak.speed > 15);
}

test "cars apart: no hits" {
    var sim_a = try launch(0, 0, ahead, 0);
    var sim_b = try launch(0, -10, back, 0);
    for ((try hitsOver(&.{ &sim_a, &sim_b })).counts) |hit_count| try expect(hit_count == 0);
}

test "a parked car touching another: a small impulse each step" {
    var sim_a = try launch(0, 0, ahead, 0);
    var sim_b = try launch(1.4 + range - 0.02, 0, ahead, 0);
    const hits = try hitsOver(&.{ &sim_a, &sim_b });
    for (hits.each, hits.counts) |step_hits, hit_count| {
        try expect(hit_count == 1);
        try expect(step_hits[0].impulse > 0 and step_hits[0].impulse < 0.2 * hatch.mass);
        try expect(step_hits[0].speed < 0.5);
    }
}

test "hits index the list given to sim_collide_cars" {
    var sim_a = try launch(0, 0, ahead, 0);
    var bare = try launch(-10, 0, ahead, 0);
    bare.car.hull = null; // takes no part
    var sim_b = try launch(1.4 + range - 0.02, 0, ahead, 0);
    const hits = try hitsOver(&.{ &sim_a, &bare, &sim_b });
    try expect(hits.counts[0] == 1 and hits.each[0][0].first == 0 and hits.each[0][0].second == 2);
}

test "contacts whose normals cancel leave both cars finite" {
    var state_a = at(.{ 0, 0, 0 }, ahead);
    var state_b = at(.{ 1.5, 0, 0 }, ahead);
    state_a.velocity = .{ 1, 0, 0 };
    const list = [_]contact.Body{ car(&state_a), car(&state_b) };
    const pairs = [_]contact.Pair{
        .{ .first = 0, .second = .{ .body = 1 }, .contact = .{ .point = .{ 0.75, -0.5, 0 }, .normal = .{ -1, 0, 0 }, .depth = 0.02 } },
        .{ .first = 0, .second = .{ .body = 1 }, .contact = .{ .point = .{ 0.75, 0.5, 0 }, .normal = .{ 1, 0, 0 }, .depth = 0.02 } },
    };
    var hits: [solver.max_hits]solver.Hit = undefined;
    _ = solver.solve(&list, &pairs, dt, &hits);
    for ([_]body.State{ state_a, state_b }) |state| for ([_]V3{ state.position, state.velocity, state.angular_velocity }) |vector| try expect(std.math.isFinite(@reduce(.Add, vector)));
}

// The pair phase as it was at 3e533b8, the bits that any rework of the collision code must keep. Each record, little
// endian: u32 car count, each car's body state going in (stateBits), u64 outHash of what came out. Recorded over
// these tests' crashes (head on and glancing at each of speeds, the T-bone, the parked touch), a car into two parked
// ones, and two free-flight runs, at each step where the cars had contacts. Turned to z up (x, -z, y) on 2026-12-04:
// the turn rounds nothing, so the records kept their bits
const pair_records = @embedFile("data/car_pairs.bin");

test "the pair phase keeps its bits" {
    var rest: []const u8 = pair_records;
    var count: usize = 0;
    while (rest.len > 0) : (count += 1) {
        const car_count = try take(u32, &rest);
        try expect(car_count >= 2 and car_count <= fork.exports.max_cars);
        var sims: [fork.exports.max_cars]sim.Sim = @splat(.{});
        var list: [fork.exports.max_cars]*sim.Sim = undefined;
        for (sims[0..car_count], list[0..car_count]) |*sim_slot, *list_slot| {
            var bits: [18]u32 = undefined;
            for (&bits) |*word| word.* = try take(u32, &rest);
            sim_slot.game.d3.body = fromBits(bits);
            list_slot.* = sim_slot;
        }
        try expect(fork.exports.sim_collide_cars(&list, car_count, dt));
        try std.testing.expectEqual(try take(u64, &rest), try outHash(list[0..car_count]));
    }
    try expect(count == 322);
}

fn take(T: type, rest: *[]const u8) !T {
    if (rest.len < @sizeOf(T)) return error.Truncated;
    defer rest.* = rest.*[@sizeOf(T)..];
    return std.mem.readInt(T, rest.*[0..@sizeOf(T)], .little);
}

fn fromBits(bits: [18]u32) body.State {
    var vectors: [6]V3 = undefined;
    for (&vectors, 0..) |*vector, index| vector.* = @bitCast(@as(@Vector(3, u32), bits[3 * index ..][0..3].*));
    return .{ .position = vectors[0], .axes = .{ vectors[1], vectors[2], vectors[3] }, .velocity = vectors[4], .angular_velocity = vectors[5] };
}

// the states and hits of the last sim_collide_cars
fn outHash(sims: []const *sim.Sim) !u64 {
    var hasher = std.hash.Wyhash.init(0);
    for (sims) |car_sim| for (stateBits(car_sim.game.d3.body)) |word| hashU32(&hasher, word);
    var hits: [solver.max_hits]solver.Hit = undefined;
    var count: u32 = undefined;
    try expect(fork.exports.sim_hits(&hits, solver.max_hits, &count));
    hashU32(&hasher, count);
    for (hits[0..count]) |hit| for ([_]u32{ hit.first, hit.second, @bitCast(hit.impulse), @bitCast(hit.speed) }) |word| hashU32(&hasher, word);
    return hasher.final();
}

fn hashU32(hasher: *std.hash.Wyhash, word: u32) void {
    hasher.update(&std.mem.toBytes(std.mem.nativeToLittle(u32, word)));
}
