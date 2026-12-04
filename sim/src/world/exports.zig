// The world in the C ABI (world.zig). Every export checks its pointers and slots; false: nothing changed
const std = @import("std");
const sim_model = @import("../sim.zig");
const zon = @import("../zon.zig");
const Car = @import("../car.zig").Car;
const chassis = @import("../shared/chassis.zig");
const V3 = @import("../shared/vec.zig").V3;
const contact = @import("contact.zig");
const Material = @import("../material.zig").Material;
const solver = @import("solver.zig");
const world_model = @import("world.zig");

const World = world_model.World;
const max_loose = world_model.max_loose;
const allocator = sim_model.allocator;

// a world of slot_count open slots, its own count: 16 for D3, 64 for RBR. null: 0 or past world max_slot_count, or no
// memory
pub export fn world_create(slot_count: u32) ?*World {
    if (slot_count == 0 or slot_count > world_model.max_slot_count) return null;
    const world = allocator.create(World) catch return null;
    world.* = World.init(slot_count) catch {
        allocator.destroy(world);
        return null;
    };
    return world;
}

pub export fn world_destroy(world: ?*World) void {
    const target = world orelse return;
    target.deinit();
    allocator.destroy(target);
}

pub export fn world_slots(world: ?*const World, count: ?*u32) bool {
    const target = world orelse return false;
    const written = count orelse return false;
    written.* = @intCast(target.slots.len);
    return true;
}

pub export fn world_loose_places() u32 {
    return max_loose;
}

// a free body as C gives it: its hull in convex pieces, each its corners in the body frame (left, back, up)
pub const FreeBody = extern struct {
    mass: f32, // kg
    inertia: [3]f32, // body frame diagonal, kg m^2
    margin: f32, // m the shape reaches past its corners
    friction: f32,
    softness: f32, // N s/m: the normal impulse per m of depth a track contact may give
    pieces: ?[*]const Piece,
    piece_count: u32,
};

pub const Piece = extern struct { corners: ?[*]const [3]f32, corner_count: u32 };

// the body copied into its own memory, at the pose with its motion; null: a null pointer, past contact.max_corners in
// all, or a value that would break a step
fn placeFree(given: ?*const FreeBody, pose: ?*const sim_model.State) ?world_model.Free {
    const body = given orelse return null;
    const start = pose orelse return null;
    if (!sim_model.validState(start.*)) return null;
    var files: std.heap.ArenaAllocator = .init(allocator);
    const free_body = copyBody(body.*, files.allocator()) catch {
        files.deinit();
        return null;
    };
    return .{ .body = free_body, .state = sim_model.fromAbi(start.*), .files = files };
}

fn copyBody(given: FreeBody, arena: std.mem.Allocator) !world_model.FreeBody {
    if (given.piece_count == 0 or given.piece_count > contact.max_corners) return error.InvalidBody;
    const given_pieces = (given.pieces orelse return error.InvalidBody)[0..given.piece_count];
    var corner_total: usize = 0;
    for (given_pieces) |piece| {
        if (piece.corners == null) return error.InvalidBody;
        corner_total += piece.corner_count;
        if (corner_total > contact.max_corners) return error.InvalidBody;
    }
    const pieces = try arena.alloc(chassis.Piece, given_pieces.len);
    for (pieces, given_pieces) |*piece, given_piece| {
        const corners = try arena.alloc(V3, given_piece.corner_count);
        for (corners, given_piece.corners.?[0..given_piece.corner_count]) |*corner, value| corner.* = value;
        piece.* = corners;
    }
    const free_body: world_model.FreeBody = .{
        .mass = given.mass,
        .inertia = given.inertia,
        .hull = .{ .pieces = pieces, .margin = given.margin, .friction = given.friction, .softness = given.softness },
    };
    const positive = given.mass > 0 and std.math.isFinite(given.mass) and for (given.inertia) |value| {
        if (!(value > 0 and std.math.isFinite(value))) break false;
    } else true;
    if (!positive or !contact.validHull(free_body.hull)) return error.InvalidBody;
    return free_body;
}

// a solid body at the pose, in an open slot: it pushes the cars and is in the snapshot
pub export fn world_add_body(world: ?*World, slot: u32, body: ?*const FreeBody, pose: ?*const sim_model.State) bool {
    const target = world orelse return false;
    if (slot >= target.slots.len or target.slots[slot] != .open) return false;
    target.addFree(slot, placeFree(body, pose) orelse return false);
    return true;
}

// a loose body at the pose, in an open place: the solid ones push it, it never pushes them, it is not in
// the snapshot, and world_step_loose steps it
pub export fn world_add_loose_body(world: ?*World, index: u32, body: ?*const FreeBody, pose: ?*const sim_model.State) bool {
    const target = world orelse return false;
    if (index >= max_loose or target.loose[index] != null) return false;
    target.addLoose(index, placeFree(body, pose) orelse return false);
    return true;
}

// false: no loose body in the place
pub export fn world_remove_loose_body(world: ?*World, index: u32) bool {
    const target = world orelse return false;
    if (index >= max_loose or target.loose[index] == null) return false;
    target.removeLoose(index);
    return true;
}

// a D3 level: its track.jpk and its materials (import/d3.py: <out>/d3/materials.zon); the DR1 cars fit to it
// (hole level-from-triangles :tags world :sev missing-system) a level only from a D3 track.jpk; rb-rowser needs to hand over its ground and fixed props as triangles with materials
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
    if (slot >= target.slots.len or target.slots[slot] != .open or !sim_model.validState(start.*)) return false;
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
    if (slot >= target.slots.len or target.slots[slot] != .open or !sim_model.validState(start.*)) return false;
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

// false: an open slot
pub export fn world_remove(world: ?*World, slot: u32) bool {
    const target = world orelse return false;
    if (slot >= target.slots.len or target.slots[slot] == .open) return false;
    target.remove(slot);
    return true;
}

// inputs: one per slot, count world_slots(); only a car's is read. The loose bodies are not stepped: a rollback
// steps again. false: dt out of (0, sim max_dt], or a car's input not finite
pub export fn world_step(world: ?*World, inputs: ?[*]const sim_model.Input, count: u32, dt: f32) bool {
    const target = world orelse return false;
    const list = inputs orelse return false;
    if (count != target.slots.len or !sim_model.validDt(dt)) return false;
    for (target.slots, list[0..count]) |slot, input| switch (slot) {
        .open, .free => {},
        .d3, .dr1 => if (!sim_model.validInput(input)) return false,
    };
    target.step(list[0..count], dt);
    return true;
}

// once a real step, after world_step, never in a rollback's steps: the loose bodies
pub export fn world_step_loose(world: ?*World, dt: f32) bool {
    const target = world orelse return false;
    if (!sim_model.validDt(dt)) return false;
    target.stepLoose(dt);
    return true;
}

pub export fn world_get_state(world: ?*const World, slot: u32, out: ?*sim_model.State) bool {
    const target = world orelse return false;
    const result = out orelse return false;
    if (slot >= target.slots.len) return false;
    switch (target.slots[slot]) {
        .open => return false,
        .d3 => |d3| result.* = sim_model.toAbi(d3.state.body),
        .dr1 => |dr1| result.* = sim_model.toAbiDr1(dr1.game.state.body),
        .free => |free| result.* = sim_model.toAbi(free.state),
    }
    return true;
}

pub export fn world_get_loose_state(world: ?*const World, index: u32, out: ?*sim_model.State) bool {
    const target = world orelse return false;
    const result = out orelse return false;
    if (index >= max_loose) return false;
    const free = target.loose[index] orelse return false;
    result.* = sim_model.toAbi(free.state);
    return true;
}

// the slot pairs the last step pushed apart, at most limit, and how many in count; first < second, slots
pub export fn world_hits(world: ?*const World, out: ?[*]solver.Hit, limit: u32, count: ?*u32) bool {
    const target = world orelse return false;
    const list = out orelse return false;
    const written = count orelse return false;
    const taken = @min(target.hit_count, limit);
    @memcpy(list[0..taken], target.hits[0..taken]);
    written.* = @intCast(taken);
    return true;
}

// whether bodies of two kinds collide (contact.Kind: 0 car, 1 free body, 2 the level); a match's setting, before
// its first step. false: a null world or a kind out of range
pub export fn world_set_kinds_meet(world: ?*World, first: u32, second: u32, meet: bool) bool {
    const target = world orelse return false;
    const first_kind = std.enums.fromInt(contact.Kind, first) orelse return false;
    const second_kind = std.enums.fromInt(contact.Kind, second) orelse return false;
    target.meets.set(first_kind, second_kind, meet);
    return true;
}

// the slots the last step pushed off the level, at most limit, and how many in count
pub export fn world_level_hits(world: ?*const World, out: ?[*]world_model.LevelHit, limit: u32, count: ?*u32) bool {
    const target = world orelse return false;
    const list = out orelse return false;
    const written = count orelse return false;
    const taken = @min(target.level_hit_count, limit);
    @memcpy(list[0..taken], target.level_hits[0..taken]);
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
