// The world in the C ABI (world.zig). Every export checks its pointers and slots; false: nothing changed
const std = @import("std");
const sim_model = @import("../sim.zig");
const zon = @import("../zon.zig");
const Car = @import("../car.zig").Car;
const Material = @import("../material.zig").Material;
const solver = @import("solver.zig");
const world_model = @import("world.zig");

const World = world_model.World;
const max_slots = world_model.max_slots;
const allocator = sim_model.allocator;

pub export fn world_create() ?*World {
    const world = allocator.create(World) catch return null;
    world.* = .{};
    return world;
}

pub export fn world_destroy(world: ?*World) void {
    const target = world orelse return;
    target.deinit();
    allocator.destroy(target);
}

pub export fn world_slots() u32 {
    return max_slots;
}

// a D3 level: its track.jpk and its materials (import/d3.py: <out>/d3/materials.zon); the DR1 cars fit to it
pub export fn world_load_track(world: ?*World, jpk_path: ?[*:0]const u8, materials_path: ?[*:0]const u8) bool {
    const target = world orelse return false;
    target.loadTrack(jpk_path orelse return false, materials_path orelse return false) catch return false;
    return true;
}

// a D3 car from its file, at rest at the pose, in an open slot
pub export fn world_add_d3_car(world: ?*World, slot: u32, car_path: ?[*:0]const u8, pose: ?*const sim_model.State) bool {
    const target = world orelse return false;
    const path = car_path orelse return false;
    const start = pose orelse return false;
    if (slot >= max_slots or target.slots[slot] != .open or !sim_model.validState(start.*)) return false;
    var files: std.heap.ArenaAllocator = .init(allocator);
    const car = zon.load(Car, allocator, files.allocator(), std.mem.span(path)) catch {
        files.deinit();
        return false;
    };
    target.addD3(slot, car, files, sim_model.fromAbi(start.*));
    return true;
}

// a DR1 car from its files (spec.save) at rest at the pose, undamaged, in an open slot, at the level's sea level;
// it borrows what the level's materials lack from its own
pub export fn world_add_dr1_car(world: ?*World, slot: u32, car_path: ?[*:0]const u8, materials_path: ?[*:0]const u8, pose: ?*const sim_model.State) bool {
    const target = world orelse return false;
    const car_file = car_path orelse return false;
    const materials_file = materials_path orelse return false;
    const start = pose orelse return false;
    if (slot >= max_slots or target.slots[slot] != .open or !sim_model.validState(start.*)) return false;
    var files: std.heap.ArenaAllocator = .init(allocator);
    addDr1(target, slot, &files, car_file, materials_file, start.*) catch {
        files.deinit();
        return false;
    };
    return true;
}

fn addDr1(world: *World, slot: u32, files: *std.heap.ArenaAllocator, car_path: [*:0]const u8, materials_path: [*:0]const u8, pose: sim_model.State) !void {
    const car = try zon.load(Car, allocator, files.allocator(), std.mem.span(car_path));
    const materials = try zon.load([]Material, allocator, files.allocator(), std.mem.span(materials_path));
    try world.addDr1(slot, car, materials, files.*, sim_model.rowsOf(pose));
}

// false: no car in the slot
pub export fn world_remove(world: ?*World, slot: u32) bool {
    const target = world orelse return false;
    if (slot >= max_slots or target.slots[slot] == .open) return false;
    target.remove(slot);
    return true;
}

// inputs: one per slot, count world_slots(); an open slot's is not read. false: dt out of (0, sim max_dt], or a taken
// slot's input not finite
pub export fn world_step(world: ?*World, inputs: ?[*]const sim_model.Input, count: u32, dt: f32) bool {
    const target = world orelse return false;
    const list = inputs orelse return false;
    if (count != max_slots or !sim_model.validDt(dt)) return false;
    for (target.slots, list[0..max_slots]) |slot, input| if (slot != .open and !sim_model.validInput(input)) return false;
    target.step(list[0..max_slots], dt);
    return true;
}

pub export fn world_get_state(world: ?*const World, slot: u32, out: ?*sim_model.State) bool {
    const target = world orelse return false;
    const result = out orelse return false;
    if (slot >= max_slots) return false;
    switch (target.slots[slot]) {
        .open => return false,
        .d3 => |d3| result.* = sim_model.toAbi(d3.state.body),
        .dr1 => |dr1| result.* = sim_model.toAbiDr1(dr1.game.state.body),
    }
    return true;
}

// the car pairs the last step pushed apart, at most limit, and how many in count; first < second, slots
pub export fn world_hits(world: ?*const World, out: ?[*]solver.Hit, limit: u32, count: ?*u32) bool {
    const target = world orelse return false;
    const list = out orelse return false;
    const written = count orelse return false;
    const taken = @min(target.hit_count, limit);
    @memcpy(list[0..taken], target.hits[0..taken]);
    written.* = @intCast(taken);
    return true;
}

pub export fn world_snapshot_size(world: ?*const World, out: ?*u32) bool {
    const target = world orelse return false;
    const result = out orelse return false;
    result.* = target.snapshotSize();
    return true;
}

// size: world_snapshot_size()
pub export fn world_snapshot(world: ?*const World, out: ?[*]u8, size: u32) bool {
    const target = world orelse return false;
    const bytes = out orelse return false;
    if (size != target.snapshotSize()) return false;
    target.snapshot(bytes[0..size]);
    return true;
}

// false: another size, or other slots taken than when the snapshot was made
pub export fn world_restore(world: ?*World, source: ?[*]const u8, size: u32) bool {
    const target = world orelse return false;
    const bytes = source orelse return false;
    return target.restore(bytes[0..size]);
}

pub export fn world_hash(world: ?*const World, out: ?*u64) bool {
    const target = world orelse return false;
    const result = out orelse return false;
    result.* = target.hash();
    return true;
}
