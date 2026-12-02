// The world of a match: one level and its cars in fixed slots (ws.md, workstream W). Made for an authoritative
// server with client rollback: every peer steps the same inputs by slot, restores the server's snapshots and
// compares hashes. Joins and leaves happen on steps the server has confirmed, so a rollback never crosses one: a
// restore needs the same slots taken. The world's level is a D3 level; a DR1 car borrows what its materials lack.
const std = @import("std");
const sim_model = @import("../sim.zig");
const body_model = @import("../shared/body.zig");
const force = @import("../d3/force.zig");
const dr1_car = @import("../dr1/car.zig");
const dr1_ground = @import("../dr1/ground.zig");
const spec = @import("../dr1/spec.zig");
const pack = @import("../shared/pack.zig");
const Car = @import("../car.zig").Car;
const Material = @import("../material.zig").Material;
const Level = @import("level.zig").Level;
const contact = @import("contact.zig");
const solver = @import("solver.zig");

const allocator = sim_model.allocator;
const Input = sim_model.Input;

pub const max_slots = contact.max_bodies;

pub const Slot = union(enum) {
    open,
    d3: D3,
    dr1: Dr1,
};

pub const D3 = struct {
    car: Car,
    state: force.State,
    files: std.heap.ArenaAllocator, // holds the car when it came from a file
};

// steps as sim_step does, on the world's tick; outside the car pairs: DR1's car-on-car was never ported
pub const Dr1 = struct {
    car: Car,
    game: sim_model.Dr1, // its state, its ground materials on the level
    materials: []const Material, // its own, to borrow from on the level
    files: std.heap.ArenaAllocator, // holds car and materials
};

const Kind = std.meta.Tag(Slot);
const d3_size = pack.packedSize(force.State);
const dr1_size = pack.packedSize(dr1_car.State);
const max_slot_size: u32 = 1 + @max(d3_size, dr1_size); // its kind, then its car's state
pub const max_snapshot_size: u32 = max_slots * max_slot_size;

fn stateSize(slot: Slot) u32 {
    return switch (slot) {
        .open => 0,
        .d3 => d3_size,
        .dr1 => dr1_size,
    };
}

// a DR1 car's ground materials on level, by the track's material index; none without a track
fn dr1Ground(own: []const Material, level: *const Level) ![]dr1_ground.Material {
    if (level.track == null) return &.{};
    const views = try allocator.alloc(Material, level.materials.len);
    defer allocator.free(views);
    sim_model.fitMaterials(.dr1, own, level.materials, views);
    return sim_model.dr1Ground(views);
}

pub const World = struct {
    level: Level = .{},
    slots: [max_slots]Slot = @splat(.open),
    hits: [solver.max_hits]solver.Hit = undefined, // of the last step, slot to slot
    hit_count: usize = 0,

    pub fn deinit(world: *World) void {
        for (0..max_slots) |slot| if (world.slots[slot] != .open) world.remove(slot);
        world.level.deinit();
    }

    // a D3 car at rest at the pose in an open slot; the slot owns files
    pub fn addD3(world: *World, slot: usize, car: Car, files: std.heap.ArenaAllocator, pose: body_model.State) void {
        var state: force.State = .{ .body = pose, .engine = .{ .rate = car.engine.idle, .mean = car.engine.idle } };
        force.rest(car, &state);
        world.slots[slot] = .{ .d3 = .{ .car = car, .state = state, .files = files } };
    }

    // a DR1 car at rest at the pose, undamaged, in an open slot, at the level's sea level; the slot owns files
    pub fn addDr1(world: *World, slot: usize, car: Car, materials: []const Material, files: std.heap.ArenaAllocator, pose: [4][4]f32) !void {
        const track_materials = try dr1Ground(materials, &world.level);
        const state = spec.init(car, pose, spec.seaLevelRaw(world.level.sea_level), spec.undamaged);
        world.slots[slot] = .{ .dr1 = .{ .car = car, .game = .{ .state = state, .track_materials = track_materials }, .materials = materials, .files = files } };
    }

    // a D3 level; the DR1 cars fit to it. On an error the old level and its fits stay
    pub fn loadTrack(world: *World, jpk_path: [*:0]const u8, materials_path: [*:0]const u8) !void {
        var next: Level = .{};
        errdefer next.deinit();
        try next.load(jpk_path, materials_path, .d3);
        try world.setLevel(next);
    }

    // the world takes level, and the DR1 cars fit to it; on an error nothing changed and level stays the caller's
    pub fn setLevel(world: *World, level: Level) !void {
        var fits: [max_slots][]dr1_ground.Material = @splat(&.{});
        errdefer for (fits) |fit| allocator.free(fit);
        for (world.slots, &fits) |slot, *fit| switch (slot) {
            .open, .d3 => {},
            .dr1 => |dr1| fit.* = try dr1Ground(dr1.materials, &level),
        };
        world.level.deinit();
        world.level = level;
        for (&world.slots, fits) |*slot, fit| switch (slot.*) {
            .open, .d3 => {},
            .dr1 => |*dr1| {
                allocator.free(dr1.game.track_materials);
                dr1.game.track_materials = fit;
                dr1.game.state.sea_level_raw = spec.seaLevelRaw(level.sea_level);
                dr1.game.state.aerodynamics.sea_level_raw = dr1.game.state.sea_level_raw;
            },
        };
    }

    pub fn remove(world: *World, slot: usize) void {
        switch (world.slots[slot]) {
            .open => {},
            .d3 => |*d3| d3.files.deinit(),
            .dr1 => |*dr1| {
                allocator.free(dr1.game.track_materials);
                dr1.files.deinit();
            },
        }
        world.slots[slot] = .open;
    }

    // each car's vehicle step with its hull against the level, in slot order, then the car pairs
    pub fn step(world: *World, inputs: *const [max_slots]Input, dt: f32) void {
        for (&world.slots, inputs) |*slot, input| switch (slot.*) {
            .open => {},
            .d3 => |*d3| sim_model.stepD3(d3.car, &d3.state, &world.level, input, dt),
            .dr1 => |*dr1| if (world.level.track) |*track| dr1.game.step(dr1.car, track, input, dt), // DR1 needs a mesh
        };
        world.collidePairs(dt);
    }

    // as sim_collide_cars: the cars with a hull push each other apart
    fn collidePairs(world: *World, dt: f32) void {
        var bodies: [max_slots]contact.Body = undefined;
        var slot_of: [max_slots]u32 = undefined;
        var count: usize = 0;
        for (&world.slots, 0..) |*slot, slot_index| switch (slot.*) {
            .open => {},
            .d3 => |*d3| {
                const hull = d3.car.hull orelse continue;
                bodies[count] = .{ .rigid = d3.car.rigid(), .hull = hull, .state = &d3.state.body };
                slot_of[count] = @intCast(slot_index);
                count += 1;
            },
            .dr1 => {},
        };
        var found: [contact.max_pairs]contact.Pair = undefined;
        const pairs = contact.collide(bodies[0..count], &found, dt);
        const hits = solver.solve(bodies[0..count], pairs, dt, &world.hits);
        for (hits) |*hit| {
            hit.first = slot_of[hit.first];
            hit.second = slot_of[hit.second];
        }
        world.hit_count = hits.len;
    }

    pub fn snapshotSize(world: *const World) u32 {
        var size: u32 = 0;
        for (world.slots) |slot| size += 1 + stateSize(slot);
        return size;
    }

    // per slot its kind, a byte, then its car's state; out.len: snapshotSize
    pub fn snapshot(world: *const World, out: []u8) void {
        var cursor = out.ptr;
        for (&world.slots) |*slot| save(slot, &cursor);
    }

    fn save(slot: *const Slot, cursor: *[*]u8) void {
        cursor.*[0] = @backingInt(std.meta.activeTag(slot.*));
        cursor.* += 1;
        switch (slot.*) {
            .open => {},
            .d3 => |*d3| pack.move(&d3.state, cursor, .save),
            .dr1 => |*dr1| pack.move(&dr1.game.state, cursor, .save),
        }
    }

    // false, and nothing changed: another size, or other slots taken
    pub fn restore(world: *World, source: []const u8) bool {
        if (source.len != world.snapshotSize()) return false;
        var at: usize = 0;
        for (world.slots) |slot| {
            if (source[at] != @backingInt(std.meta.activeTag(slot))) return false;
            var cursor = source.ptr + at + 1;
            const fits = switch (slot) {
                .open => true,
                .d3 => pack.fits(force.State, &cursor),
                .dr1 => pack.fits(dr1_car.State, &cursor),
            };
            if (!fits) return false; // an enum's bytes name no tag
            at += 1 + stateSize(slot);
        }
        var cursor = source.ptr;
        for (&world.slots) |*slot| {
            cursor += 1;
            switch (slot.*) {
                .open => {},
                .d3 => |*d3| pack.move(&d3.state, &cursor, .load),
                .dr1 => |*dr1| pack.move(&dr1.game.state, &cursor, .load),
            }
        }
        return true;
    }

    // over the snapshot's bytes, a slot at a time
    pub fn hash(world: *const World) u64 {
        var hasher: std.hash.Wyhash = .init(0);
        var bytes: [max_slot_size]u8 = undefined;
        for (&world.slots) |*slot| {
            var cursor: [*]u8 = &bytes;
            save(slot, &cursor);
            hasher.update(bytes[0 .. 1 + stateSize(slot.*)]);
        }
        return hasher.final();
    }
};

comptime {
    std.debug.assert(@backingInt(Kind.open) == 0 and @backingInt(Kind.d3) == 1 and @backingInt(Kind.dr1) == 2); // the snapshot's kind bytes
}
