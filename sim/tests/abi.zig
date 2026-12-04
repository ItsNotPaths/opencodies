// The C ABI against what C can hand it: null pointers, values that would panic deep in a step, sizes that do not
// match, snapshot bytes that name no enum tag. Each is refused, and the car or world stays as it was.
const std = @import("std");
const abi = @import("abi");

const sim = abi.sim;
const view = abi.view;
const fork = abi.fork;
const exports = abi.world_exports;
const pack = abi.pack;
const expect = std.testing.expect;

const coupe_path = "data/cars/coupe.zon";
const materials_path = "data/materials/generic.zon";
const nan = std.math.nan(f32);
const infinity = std.math.inf(f32);

const pose: sim.State = .{ .position = .{ 0, 0.45, 0 }, .axes = .{ .{ 1, 0, 0 }, .{ 0, 1, 0 }, .{ 0, 0, 1 } }, .velocity = @splat(0), .angular_velocity = @splat(0) };

fn hashOf(car: *const sim.Sim) !u64 {
    var hash: u64 = undefined;
    try expect(sim.sim_hash(car, &hash));
    return hash;
}

test "every one-car export refuses null pointers" {
    var state: sim.State = undefined;
    var view_state: view.CarView = undefined;
    var number: u32 = undefined;
    var gear: i32 = undefined;
    var length: f32 = undefined;
    var hash: u64 = undefined;
    var bytes: [4]u8 = undefined;
    var corners: [1][3][3]f32 = undefined;
    var codes: [1][4]u8 = undefined;
    var dr1_state: *abi.dr1_car.State = undefined;
    var hits: [4]abi.Hit = undefined;
    sim.sim_destroy(null);
    try expect(!sim.sim_load_track(null, "a", "b"));
    try expect(!sim.sim_load_dr1_track(null, "a", "b"));
    try expect(!sim.sim_load_dr1_level(null, "a", "b", "c", 0));
    try expect(!sim.sim_load_d3_car(null, "a", "b", &pose));
    try expect(!sim.sim_load_dr1_car(null, "a", "b", &pose, 0));
    try expect(!sim.sim_load_dr1_car_on_level(null, "a", "b", &pose));
    try expect(!sim.sim_load_fh_car(null, "a", "b", &pose));
    try expect(!sim.sim_dt(null, &length));
    try expect(!sim.sim_dr1_state(null, &dr1_state));
    try expect(!sim.sim_track_height(null, 0, 0, &length));
    try expect(!sim.sim_set_state(null, &pose));
    try expect(!sim.sim_get_state(null, &state));
    try expect(!sim.sim_snapshot_size(null, &number));
    try expect(!sim.sim_snapshot(null, &bytes, bytes.len));
    try expect(!sim.sim_restore(null, &bytes, bytes.len));
    try expect(!sim.sim_hash(null, &hash));
    try expect(!sim.sim_step(null, &.{}, sim.d3_dt));
    try expect(!sim.sim_fh_gearbox(null, 0));
    try expect(!view.sim_load_mesh(null, &corners, &codes, 1, materials_path));
    try expect(!view.view_track_triangle_count(null, &number));
    try expect(!view.view_track_triangles(null, &corners, &codes, 1, &number));
    try expect(!view.view_car(null, &view_state));
    try expect(!view.view_top_gear(null, &number));
    try expect(!view.view_gear(null, &gear));
    try expect(!fork.sim_collide_cars(null, 0, sim.d3_dt));
    try expect(!fork.sim_hits(null, 4, &number));
    try expect(!fork.sim_hits(&hits, 4, null));

    const car = sim.sim_create() orelse return error.OutOfMemory;
    defer sim.sim_destroy(car);
    try expect(!sim.sim_load_track(car, null, "b"));
    try expect(!sim.sim_load_d3_car(car, null, materials_path, &pose));
    try expect(!sim.sim_load_d3_car(car, "a", null, &pose));
    try expect(!sim.sim_load_d3_car(car, "a", materials_path, null));
    try expect(!sim.sim_dt(car, null));
    try expect(!sim.sim_dr1_state(car, null));
    try expect(!sim.sim_track_height(car, 0, 0, null));
    try expect(!sim.sim_set_state(car, null));
    try expect(!sim.sim_get_state(car, null));
    try expect(!sim.sim_snapshot_size(car, null));
    try expect(!sim.sim_snapshot(car, null, sim.d3_snapshot_size));
    try expect(!sim.sim_restore(car, null, sim.d3_snapshot_size));
    try expect(!sim.sim_hash(car, null));
    try expect(!sim.sim_step(car, null, sim.d3_dt));
    try expect(!view.sim_load_mesh(car, null, &codes, 1, materials_path));
    try expect(!view.sim_load_mesh(car, &corners, null, 1, materials_path));
    try expect(!view.sim_load_mesh(car, &corners, &codes, 1, null));
    try expect(!view.view_car(car, null));
    try expect(!view.view_gear(car, null));
    try expect(!view.view_top_gear(car, null));
    try expect(!fork.sim_collide_cars(&[_]?*sim.Sim{ car, null }, 2, sim.d3_dt));
}

test "values that would panic in a step are refused, and the car stays as it was" {
    const car = sim.sim_create() orelse return error.OutOfMemory;
    defer sim.sim_destroy(car);
    const before = try hashOf(car);
    for ([_]f32{ 0, -sim.d3_dt, nan, infinity, sim.max_dt * 2 }) |dt| try expect(!sim.sim_step(car, &.{}, dt));
    for ([_]f32{ nan, infinity }) |bad| {
        try expect(!sim.sim_step(car, &.{ .throttle = bad }, sim.d3_dt));
        try expect(!sim.sim_step(car, &.{ .steer = bad }, sim.d3_dt));
        var bad_pose = pose;
        bad_pose.velocity[1] = bad;
        try expect(!sim.sim_set_state(car, &bad_pose));
        try expect(!sim.sim_load_dr1_car(car, coupe_path, materials_path, &bad_pose, 0));
    }
    for ([_]f64{ std.math.nan(f64), std.math.inf(f64), 1e300 }) |sea_level| try expect(!sim.sim_load_dr1_car(car, coupe_path, materials_path, &pose, sea_level));
    try expect(before == try hashOf(car));
    var length: f32 = undefined;
    try expect(sim.sim_dt(car, &length) and length == sim.d3_dt); // still the D3 car
    try expect(sim.sim_step(car, &.{}, sim.max_dt));
}

test "a mesh needs 1 to max triangles, finite corners and a materials file" {
    const car = sim.sim_create() orelse return error.OutOfMemory;
    defer sim.sim_destroy(car);
    var corners = [1][3][3]f32{.{ .{ 0, 0, 0 }, .{ 0, 0, 1 }, .{ 1, 0, 0 } }};
    const codes = [1][4]u8{"TSD*".*};
    var number: u32 = undefined;
    try expect(!view.sim_load_mesh(car, &corners, &codes, 0, materials_path));
    try expect(!view.sim_load_mesh(car, &corners, &codes, (1 << 24) + 1, materials_path));
    try expect(!view.sim_load_mesh(car, &corners, &codes, 1, "no/such/materials.zon"));
    corners[0][1][2] = nan;
    try expect(!view.sim_load_mesh(car, &corners, &codes, 1, materials_path));
    try expect(!view.view_track_triangle_count(car, &number)); // no track yet
    corners[0][1][2] = 1;
    try expect(view.sim_load_mesh(car, &corners, &codes, 1, materials_path));
    try expect(view.view_track_triangle_count(car, &number) and number == 1);
}

test "values a car has none of are false, not a marker" {
    const car = sim.sim_create() orelse return error.OutOfMemory;
    defer sim.sim_destroy(car);
    var gear: i32 = undefined;
    var top: u32 = undefined;
    var height: f32 = undefined;
    var dr1_state: *abi.dr1_car.State = undefined;
    try expect(!view.view_gear(car, &gear)); // a D3 gear is the input's
    try expect(!view.view_top_gear(car, &top));
    try expect(!sim.sim_track_height(car, 0, 0, &height)); // no track
    try expect(!sim.sim_dr1_state(car, &dr1_state));
    try expect(sim.sim_load_dr1_car(car, coupe_path, materials_path, &pose, 0));
    try expect(!sim.sim_step(car, &.{}, sim.dr1_dt)); // DR1 needs a track
    try expect(sim.sim_dr1_state(car, &dr1_state));
    try expect(view.view_gear(car, &gear));
}

test "sim_collide_cars refuses a car twice, too many cars and a bad dt" {
    var cars: [9]*sim.Sim = undefined;
    for (&cars) |*car| car.* = sim.sim_create() orelse return error.OutOfMemory;
    defer for (cars) |car| sim.sim_destroy(car);
    var list: [9]?*sim.Sim = undefined;
    for (&list, cars) |*entry, car| entry.* = car;
    try expect(!fork.sim_collide_cars(&list, 9, sim.d3_dt));
    try expect(!fork.sim_collide_cars(&[_]?*sim.Sim{ cars[0], cars[0] }, 2, sim.d3_dt));
    try expect(!fork.sim_collide_cars(&list, 2, infinity));
    try expect(fork.sim_collide_cars(&list, 8, sim.d3_dt));
}

// the packed offset of T's first exhaustive enum
fn firstEnum(comptime T: type) ?usize {
    switch (@typeInfo(T)) {
        .@"struct" => |struct_info| {
            var offset: usize = 0;
            inline for (struct_info.field_types) |Type| {
                if (firstEnum(Type)) |inside| return offset + inside;
                offset += pack.packedSize(Type);
            }
            return null;
        },
        .array => |array_info| return firstEnum(array_info.child),
        .@"enum" => |enum_info| return if (enum_info.mode == .exhaustive) 0 else null,
        else => return null,
    }
}

test "a snapshot whose enum bytes name no tag is refused, and nothing changes" {
    @setEvalBranchQuota(100_000);
    const at = comptime firstEnum(abi.dr1_car.State).?;
    const car = sim.sim_create() orelse return error.OutOfMemory;
    defer sim.sim_destroy(car);
    try expect(sim.sim_load_dr1_car(car, coupe_path, materials_path, &pose, 0));
    var saved: [sim.dr1_snapshot_size]u8 = undefined;
    try expect(sim.sim_snapshot(car, &saved, saved.len));
    try expect(!sim.sim_snapshot(car, &saved, saved.len - 1));
    try expect(!sim.sim_restore(car, &saved, saved.len + 1));
    const before = try hashOf(car);
    saved[at] = 0xff;
    try expect(!sim.sim_restore(car, &saved, saved.len));
    try expect(before == try hashOf(car));

    var world = try abi.world.World.init(16);
    defer world.deinit();
    try expect(exports.world_add_dr1_car(&world, 0, coupe_path, materials_path, &pose));
    var world_saved: [16 * abi.world.max_slot_size]u8 = undefined;
    var size: u32 = undefined;
    try expect(exports.world_snapshot_size(&world, &size));
    try expect(exports.world_snapshot(&world, &world_saved, size));
    const world_before = world.hash();
    world_saved[1 + at] = 0xff; // after slot 0's kind byte
    try expect(!exports.world_restore(&world, &world_saved, size));
    try expect(world_before == world.hash());
}

test "the world refuses a bad dt, an input that is not finite in a taken slot, a pose that is not finite" {
    var world = try abi.world.World.init(16);
    defer world.deinit();
    try expect(exports.world_add_d3_car(&world, 0, "data/cars/hatch.zon", &pose));
    var bad_pose = pose;
    bad_pose.position[0] = nan;
    try expect(!exports.world_add_d3_car(&world, 1, "data/cars/hatch.zon", &bad_pose));
    try expect(!exports.world_add_dr1_car(&world, 1, coupe_path, materials_path, &bad_pose));
    var inputs: [16]sim.Input = @splat(.{});
    try expect(!exports.world_step(&world, &inputs, inputs.len, infinity));
    try expect(!exports.world_step(&world, &inputs, inputs.len, sim.max_dt * 2));
    inputs[3].throttle = nan; // an open slot's input is not read
    try expect(exports.world_step(&world, &inputs, inputs.len, sim.d3_dt));
    inputs[0].brake = infinity;
    try expect(!exports.world_step(&world, &inputs, inputs.len, sim.d3_dt));
}
